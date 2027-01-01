"""Linux lab actuator. Run on the host with an isolated, authenticated game X server."""
import ctypes as c
import fcntl
import math
import os
from pathlib import Path
import socket
import signal
import struct
import time
import threading

from terminal_brake import braking, permitted, parked
from transport import timing, NEUTRAL_AFTER, LEASE_LIMIT, SURVEY_LIMIT, StaleFrame, FRAME, SOCKET, TRIP_FIELDS, read_frame, require_destination, rolling_pose


class Pad:
    def __init__(self):
        self.fd = os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
        def enable(op, value):
            fcntl.ioctl(self.fd, 0x40045500 + op, value)
        enable(100, 1)
        enable(100, 3)
        for key in (304, 305, 307, 308, 310, 311, 314, 315, 316, 317, 318):
            enable(101, key)
        for axis in (0, 1, 2, 3, 4, 5, 16, 17):
            enable(103, axis)
            lo, hi = (0, 255) if axis in (2, 5) else (-1, 1) if axis >= 16 else (-32768, 32767)
            fcntl.ioctl(self.fd, 0x401c5504, struct.pack('H6i', axis, 0, lo, hi, 0, 0, 0))
        fcntl.ioctl(self.fd, 0x405c5503, struct.pack('4H80sI', 3, 0x45e, 0x28e, 0x114,
                                                   b'SilverhandAutopilot', 0))
        fcntl.ioctl(self.fd, 0x5501)

    def emit(self, steer=0, rt=0, lt=0, hand=0):
        events = [(3, 0, round(steer*32767)), (3, 5, round(rt*255)),
                  (3, 2, round(lt*255)), (1, 304, int(hand)), (0, 0, 0)]
        data = b''.join(struct.pack('llHHi', 0, 0, *e) for e in events)
        if os.write(self.fd, data) != len(data):
            raise OSError("short input write")
        if timing:
            timing("uinput",*(e[2] for e in events[:4]))


x = c.CDLL("libX11.so.6")
x.XOpenDisplay.restype = c.c_void_p


def camera_only(settings):
    """A rebinding, duplicate or unreadable vehicle table keeps takeover."""
    import json
    try:
        groups=json.loads(settings.read_text())['data']
        rows=[g['options'] for g in groups if g['group_name']=='/key_bindings/SettingsVehicle']
        return (len(rows)==1 and
                [o['name'] for o in rows[0] if o['value']=='IK_Q']==['vehicleToggleCam'])
    except (OSError,ValueError,TypeError,KeyError):
        return False


class Display:
    def __init__(self, name):
        self.allowed = {}
        self.d = c.c_void_p(x.XOpenDisplay(name))
        if not self.d:
            raise RuntimeError("display unavailable")

    def permit_view_keys(self,camera):
        # Focus changes and all other keys, including Tab, still revoke.
        for name in (b"Alt_L",b"Alt_R")+((b"q",) if camera else ()):
            code=x.XKeysymToKeycode(self.d,x.XStringToKeysym(name))
            if 0 < code < 256:
                self.allowed[code//8]=self.allowed.get(code//8,0)|(1<<(code%8))

    def check(self, window):
        active = c.c_ulong()
        keys = c.create_string_buffer(32)
        x.XGetInputFocus(self.d, c.byref(active), c.byref(c.c_int()))
        x.XQueryKeymap(self.d, keys)
        if any(b & ~self.allowed.get(i,0) for i,b in enumerate(keys.raw)):
            raise ValueError("manual")
        if active.value != window:
            raise ValueError("focus " + hex(active.value))


class DelayedDecision(ValueError):
    """A valid, in-order command missed its delivery deadline."""


def validate(packet, last, current, now):
    seq, stamp, steer, rt, lt, hand = map(float, packet.split())
    if not (last < seq <= current <= seq+3 and seq.is_integer()):
        raise ValueError(f"sequence rejected last={last} command={seq} frame={current}")
    if not (-1 <= steer <= 1 and 0 <= rt <= 1 and 0 <= lt <= 1 and not rt*lt and hand in (0,1)
            and not (hand and (rt or lt))):
        raise ValueError("invalid control combination")
    if not 0 <= now-stamp < .055:
        error=DelayedDecision if .055<=now-stamp<.085 else ValueError
        raise error(f"command age {(now-stamp)*1000:.2f} ms")
    return seq, (steer, rt, lt, hand)


def powered_turn(packet,last,current,now,fields,a,began):
    """Allow a short tagged pulse only inside a matching loose-corners lease."""
    parts=packet.split()
    if len(parts)!=6 or float(parts[3])!=1 or float(parts[5])!=1:
        raise ValueError('invalid slide pulse')
    parts[3]=b'0'
    seq,(steer,_,brake,hand)=validate(b' '.join(parts),last,current,now)
    if (fields[4] not in (b'29',b'37') or fields[5:8]!=[b'0',b'hoon',b'1']
            or not any(map(float,fields[8:11])) or current-seq>1
            or len(a)!=25 or abs(steer)!=.79 or brake or now-float(parts[1])>.035
            or not 0<=now-began<.36 or not 0<float(a[4])<=.06
            or not 8<=math.hypot(*map(float,a[8:10]))<=16
            or float(a[19]) or float(a[20])!=1800 or float(a[16])>.05):
        raise ValueError('outside slide envelope')
    return seq,(steer,1.,0.,hand)


def terminal_only(first, a):
    goal = tuple(map(float, first[21:24]))
    here = tuple(map(float, a[5:8]))
    missing = tuple(map(float, a[21:24])) == (0.,0.,0.)
    return missing and permitted(goal,here,math.hypot(*map(float,a[8:10])))


class NeutralGuard:
    """One writer lock, one device. The timer may only release controls.

    The X11 connection can stall inside a synchronous call. Its owner
    remains responsible for vetoes, generation changes and reacquisition.
    Never infer that a new control was accepted from the timer.
    """
    def __init__(self, emit):
        self.emit = emit
        self.cv = threading.Condition()
        self.until = None
        self.tripped = False
        self.closed = False
        self.error = None
        self.timer = threading.Thread(target=self._watch, daemon=True)

    def __enter__(self):
        self.timer.start()
        return self

    def __exit__(self, *exc):
        with self.cv:
            self.closed = True
            self.cv.notify_all()
        self.timer.join()
        self.emit()

    def _watch(self):
        with self.cv:
            while not self.closed:
                if self.until is None:
                    self.cv.wait()
                    continue
                left = self.until - time.monotonic()
                if left > 0:
                    self.cv.wait(left)
                    continue
                self.tripped = True
                self.until = None
                try:
                    self.emit()
                    if timing:
                        timing("neutral_timeout")
                except OSError as exc:
                    self.error = exc
                    return

    def clear(self):
        with self.cv:
            if self.error:
                raise self.error
            self.emit()
            self.until = None
            self.tripped = False
            self.cv.notify()

    def send(self, controls, accepted):
        with self.cv:
            if self.error:
                raise self.error
            now = time.monotonic()
            if (self.closed or self.tripped or now >= accepted + NEUTRAL_AFTER or
                    (self.until is not None and now >= self.until)):
                raise ValueError("missed output deadline")
            self.emit(*controls)
            self.until = accepted + NEUTRAL_AFTER if any(controls) else None
            self.cv.notify()


def session(conn, pad, host, game, terminal, window, *, trip=False, neutral=None):
    if trip:
        request=FRAME.with_name("request")
        original=request.read_bytes()
        fields=original.split()
        if len(fields)!=TRIP_FIELDS or fields[0]!=fields[-1]:
            raise ValueError("no trip")
    rolling=trip and fields[0].endswith(b'-roll')
    first = read_frame(live=True) if rolling else read_frame()
    if trip:
        # No lease or commands yet. CET can truncate between engine and
        # pad reads. Retry only an empty file under the same request.
        until=time.monotonic()+.012
        for _ in range(8):
            if first is not None or time.monotonic()>=until:
                break
            if request.read_bytes()!=original:
                raise ValueError("trip ended")
            time.sleep(.0005)
            first=read_frame(live=True) if rolling else read_frame()
        if request.read_bytes()!=original:
            raise ValueError("trip ended")
    if first is None:
        raise ValueError("empty observer before arm")
    if rolling:
        if not rolling_pose(*(float(first[k]) for k in (8,9,11,12,19,4))):
            raise ValueError("unstable moving start")
    elif not abs(float(first[8]))+abs(float(first[9])) <= .35:
        raise ValueError("park first")
    if trip and fields[1:2]+fields[3:4]!=[word.encode() for word in first[1:3]]:
        raise ValueError("stale trip")
    if trip:
        require_destination(fields,first[21:24])
        from transport import require_plant
        require_plant(fields[0],first)
    seq = seen = int(first[0])
    start = time.monotonic()
    last_send = start
    confirmed = start
    survey_seq = None
    draining = False
    fresh = None
    stopping = None
    generation=0
    holding=False
    pulse=None
    release = neutral.clear if neutral is not None else pad.emit
    def suspend():
        nonlocal draining, fresh, generation
        if not draining:
            release()
            if timing:
                timing("suspend",seen,generation,now-last_send,current if a else -1)
            draining=True
            if trip:
                # A command already queued at the hitch cannot pass this fence.
                generation+=1
                conn.send(f'reset {generation}'.encode())
        fresh=None
    conn.settimeout(.003)
    conn.send(b'armed')
    while True:
        try:
            msg = conn.recv(128)
            if timing and msg:
                timing("packet",msg.partition(b' ')[0].decode('ascii','replace'))
            if not msg:
                return
        except socket.timeout:
            msg = None
        if trip and request.read_bytes()!=original:
            raise ValueError("trip ended")
        if timing: checked_at = time.monotonic()
        host.check(terminal)
        if timing: host_done = time.monotonic()
        game.check(window)
        if timing and time.monotonic() - checked_at >= .010:
            timing('display_delay', host_done-checked_at, time.monotonic()-host_done)
        deadline=float(os.getenv('SILVERHAND_UNTIL') or Path('end').read_text())
        if Path('alert').exists() or Path('cancel').exists() or not time.time()<deadline:
            raise ValueError("lab stop")
        if not (sole_pad(pad) if isinstance(pad,Pad) else len(controllers())==1):
            raise ValueError("other controller")
        try:
            a=read_frame(live=True) if trip else read_frame()
        except StaleFrame:
            if not trip:
                raise
            a=None
        now=time.monotonic()
        if now-confirmed >= (LEASE_LIMIT if trip else .30) or now-last_send>=SURVEY_LIMIT:
            raise ValueError("expired")
        if now-start > (610 if trip else 150) and not holding:
            raise ValueError("expired")
        if not a:
            suspend()
            continue
        if trip:
            require_plant(fields[0],a)
        current=int(a[0])
        if a[1:3]!=first[1:3] or current<seen:
            raise ValueError("vehicle, epoch or goal changed")
        if trip and float(a[4])>=LEASE_LIMIT:
            raise ValueError("expired")
        if ((not draining and now-last_send>=NEUTRAL_AFTER) or
                (trip and current>seen and float(a[4])>=NEUTRAL_AFTER)):
            suspend()
        seen=current
        if a[21:24]!=first[21:24] or stopping is not None:
            if not terminal_only(first,a):
                raise ValueError("goal changed")
            if stopping is None:
                stopping=now
                release()
        if not msg:
            continue
        probe=survey=slide=False
        if trip:
            parts=msg.split()
            if len(parts)==8 and parts[-1]==b'slide':
                slide=True
                parts.pop()
            if len(parts)==8 and parts[-1] in (b'park',b'survey'):
                probe=parts.pop()==b'park'
                survey=not probe
            tag=int(parts.pop()) if len(parts)==7 else 0
            if tag<generation:
                continue
            if tag!=generation:
                raise ValueError('unknown lease generation')
            msg=b' '.join(parts)
        try:
            if slide:
                if draining or stopping is not None:
                    raise ValueError('slide outside active control')
                if pulse is None or now-pulse>4:
                    pulse=now
                seq,controls=powered_turn(msg,seq,seen,now,fields,a,pulse)
            else:
                seq,controls=validate(msg,seq,seen,now)
        except DelayedDecision:
            if not trip:
                raise
            seq=int(float(msg.split()[0]))
            suspend()
            continue
        if survey:
            # Several *live* long frames can exceed one command lease.
            # This packet is incapable of moving the pad or supplying
            # either decision in the pair required after a suspension.
            fresh=None
            if any(controls) or not draining or generation==0 or stopping is not None:
                raise ValueError("invalid recovery observation")
            if (seq!=seen or now-float(msg.split()[1])>.025 or
                    float(a[4])<NEUTRAL_AFTER or float(a[19]) or
                    math.hypot(*map(float,a[8:10]))<=4 or not any(map(float,a[21:24]))):
                survey_seq=None
                continue
            if survey_seq is not None and seq==survey_seq+1:
                confirmed=now
            survey_seq=seq
            continue
        # A short frame can interrupt a run of long recovery surveys.
        # A live, brake-only first decision after a matched survey proves
        # the owner is still present. It never emits a brake, replaces
        # either motion check or moves the absolute no-output deadline.
        previous_survey,survey_seq=survey_seq,None
        if draining:
            if (seq!=seen or now-float(msg.split()[1])>.025 or
                    trip and float(a[4])>=NEUTRAL_AFTER):
                fresh=None
                continue
            if fresh is None or now-fresh>=NEUTRAL_AFTER:
                if (trip and not probe and stopping is None and previous_survey==seq-1
                        and controls[2]>0 and not any((controls[0],controls[1],controls[3]))
                        and not float(a[19]) and math.hypot(*map(float,a[8:10]))>4
                        and any(map(float,a[21:24]))):
                    confirmed=now
                fresh=now
                continue
            draining,fresh=False,None
        rest=trip and parked(tuple(map(float,first[21:24])),tuple(map(float,a[5:8])),
                             math.hypot(*map(float,a[8:10]))) and not float(a[19])
        if probe and any(controls):
            raise ValueError("motion in parking probe")
        # Missing pin permits only braking or an explicit, stationary
        # neutral probe for this original goal. A rejected probe never ACKs.
        if probe and (seq!=seen or now-float(msg.split()[1])>.025):
            rest=False
        if probe and not rest:
            controls=(0,0,0,1)
        if stopping is not None:
            u=sum(float(x)*float(y) for x,y in zip(a[8:11],a[11:14]))
            controls=braking(u,now-stopping,neutral=probe and rest)
        holding=trip and controls==(0,0,0,1) and math.hypot(*map(float,a[8:10]))<.14
        if neutral is not None:
            neutral.send(controls, now)
        else:
            pad.emit(*controls)
        if timing:
            timing("delivered",int(seq),current,generation,now,*controls)
        confirmed=last_send=now
        if probe and rest and not any(controls):
            conn.send(f'park {int(seq)}'.encode())


def controllers():
    """An absolute remote pointer can also have a Linux legacy joystick node.
    Match only its exact mouse buttons and XY capability set. Unknowns veto.
    """
    def pointer(node):
        try:
            device=node/'device'
            return (device.joinpath('name').read_text().strip()=='libvirtualhid Mouse (Absolute)'
                    and device.joinpath('modalias').read_text().strip()==
                    'input:b0003v1209p0003e0001-e0,1,3,k110,111,112,113,114,ra0,1,mlsfw')
        except (OSError,UnicodeError):
            return False
    return [node for node in Path('/sys/class/input').glob('js*') if not pointer(node)]


def standby():
    """Create a neutral device before an offline game enumerates inputs."""
    if controllers():
        raise ValueError('other controller present')
    pad=Pad()
    pad.emit()
    return pad


def sole_pad(pad):
    # UI_GET_SYSNAME identifies the kernel input node belonging to this fd.
    name=fcntl.ioctl(pad.fd,0x8040552c,bytes(64)).split(b'\0',1)[0].decode('ascii')
    root=Path('/sys/class/input')
    nodes=controllers()
    return (name.startswith("input") and name[5:].isdigit() and
            len(nodes)==1 and (nodes[0]/'device').samefile(root/name))


def main(prepared=None, args=None, *, trip_seconds=None):
    import sys
    args=sys.argv[1:] if args is None else args
    direct=args[2:]==["--trip-window"]
    if not direct and args[2:]!=["--trip"]:
        raise ValueError('an explicit trip mode is required')
    if trip_seconds is not None and (prepared is None or not direct or
            type(trip_seconds) is not int or not 1<=trip_seconds<=3600):
        raise ValueError('per-trip deadline requires a supervised personal controller')
    if prepared is not None and not sole_pad(prepared):
        raise ValueError('controller ownership changed')
    def shutdown(*_):
        raise SystemExit()
    signal.signal(signal.SIGTERM,shutdown)
    # Independent sessions in different directories cannot share the same observer.
    lock=os.open(FRAME.parent,os.O_RDONLY|os.O_DIRECTORY)
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    terminal, window = (int(arg, 0) for arg in args[:2])
    host = Display(None)
    if direct:
        if terminal!=window or not window or not os.environ.get('DISPLAY'):
            raise ValueError('private game window mismatch')
        game=host
    else:
        os.environ['XAUTHORITY'] = os.getenv('SILVERHAND_AUTH') or str(Path('auth').absolute())
        game = Display(os.getenv('SILVERHAND_DISPLAY',':91').encode())
    settings=os.getenv('SILVERHAND_SETTINGS') or (
        'clone/pfx/drive_c/users/steamuser/AppData/Local/CD Projekt Red/Cyberpunk 2077/UserSettings.json')
    for display in (host,game):
        display.permit_view_keys(camera_only(Path(settings)))
    os.umask(0o077)
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as listener:
        listener.bind(SOCKET)
        try:
            pad = standby() if prepared is None else prepared
            listener.listen(0)
            print("neutral", flush=True)
            while True:
                with listener.accept()[0] as conn:
                    try:
                        # The personal supervisor owns the game lifetime.
                        # Start one bounded deadline per new connection,
                        # never extend a lease during an active ride.
                        if trip_seconds is not None:
                            os.environ['SILVERHAND_UNTIL']=str(time.time()+trip_seconds)
                        with NeutralGuard(pad.emit) as neutral:
                            session(conn, pad, host, game, terminal, window,
                                    trip=True, neutral=neutral)
                    except (ValueError, OSError) as e:
                        print(time.time(), e, flush=True)
                    finally:
                        pad.emit()
        finally:
            Path(SOCKET).unlink(missing_ok=True)


if __name__ == '__main__':
    main()
