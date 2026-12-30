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

from terminal_brake import braking, permitted, parked
from transport import NEUTRAL_AFTER, LEASE_LIMIT, SURVEY_LIMIT, StaleFrame, FRAME, SOCKET, TRIP_FIELDS, read_frame, require_destination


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


def terminal_only(first, a):
    goal = tuple(map(float, first[21:24]))
    here = tuple(map(float, a[5:8]))
    missing = tuple(map(float, a[21:24])) == (0.,0.,0.)
    return missing and permitted(goal,here,math.hypot(*map(float,a[8:10])))


def session(conn, pad, host, game, terminal, window, *, trip=False):
    if trip:
        request=FRAME.with_name("request")
        original=request.read_bytes()
        fields=original.split()
        if len(fields)!=TRIP_FIELDS or fields[0]!=fields[-1]:
            raise ValueError("no trip")
    first = read_frame()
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
            first=read_frame()
        if request.read_bytes()!=original:
            raise ValueError("trip ended")
    if first is None:
        raise ValueError("empty observer before arm")
    if not abs(float(first[8]))+abs(float(first[9])) <= .35:
        raise ValueError("park first")
    if trip and fields[1:2]+fields[3:4]!=[word.encode() for word in first[1:3]]:
        raise ValueError("stale trip")
    if trip:
        require_destination(fields,first[21:24])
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
    def suspend():
        nonlocal draining, fresh, generation
        if not draining:
            pad.emit()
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
            if not msg:
                return
        except socket.timeout:
            msg = None
        if trip and request.read_bytes()!=original:
            raise ValueError("trip ended")
        host.check(terminal)
        game.check(window)
        deadline=float(os.getenv('SILVERHAND_UNTIL') or Path('end').read_text())
        if Path('alert').exists() or Path('cancel').exists() or not time.time()<deadline:
            raise ValueError("lab stop")
        if list(Path('/sys/class/input').glob('js*')) != [Path('/sys/class/input/js0')]:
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
                pad.emit()
        if not msg:
            continue
        probe=survey=False
        if trip:
            parts=msg.split()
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
        pad.emit(*controls)
        confirmed=last_send=now
        if probe and rest and not any(controls):
            conn.send(f'park {int(seq)}'.encode())


def main():
    import sys
    direct=sys.argv[3:]==["--trip-window"]
    if not direct and sys.argv[3:]!=["--trip"]:
        raise ValueError('an explicit trip mode is required')
    if any(Path('/sys/class/input').glob('js*')):
        raise ValueError('other controller present')
    def shutdown(*_):
        raise SystemExit()
    signal.signal(signal.SIGTERM,shutdown)
    # Independent sessions in different directories cannot share the same observer.
    lock=os.open(FRAME.parent,os.O_RDONLY|os.O_DIRECTORY)
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    terminal, window = (int(arg, 0) for arg in sys.argv[1:3])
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
            pad = Pad()
            listener.listen(0)
            print("neutral", flush=True)
            while True:
                with listener.accept()[0] as conn:
                    try:
                        session(conn, pad, host, game, terminal, window, trip=True)
                    except (ValueError, OSError) as e:
                        print(time.time(), e, flush=True)
                    finally:
                        pad.emit()
        finally:
            Path(SOCKET).unlink(missing_ok=True)


if __name__ == '__main__':
    main()
