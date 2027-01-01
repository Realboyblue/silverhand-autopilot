"""Frame protocol shared by portable driver and optional Linux actuator."""
import math
import os
from pathlib import Path
import time
import socket


# Optional private capture. No filesystem writes, retries, waiting for a
# collector, or backpressure into either the safety loop or the planner.
def timing_sink():
    path=os.getenv('SILVERHAND_TIMING')
    if not path:
        return None
    try:
        sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
        sock.setblocking(False)
        sock.connect(path)
    except OSError:
        return None
    def record(kind,*values):
        try:
            sock.send((' '.join(map(str,(time.monotonic_ns(),kind,*values)))).encode())
        except OSError:
            pass
    return record


timing=timing_sink()

MOD = Path(os.environ.get("SILVERHAND_GAME", "game")) / "bin/x64/plugins/cyber_engine_tweaks/mods/SilverhandAutopilot"
FRAME = MOD / "frame"
SOCKET = "driver.sock"

TRIP_FIELDS = 12
NEUTRAL_AFTER = .085
# Maximum silence from either observer or trip owner. Stale input, queued
# decisions and an ordinary neutral cannot renew it.
LEASE_LIMIT = .60
# An uninterrupted series of live, matched recovery observations can buy
# two additional windows without a motion command. Never coast indefinitely.
SURVEY_LIMIT = 3*LEASE_LIMIT


class StaleFrame(ValueError):
    """Well-formed but too old to authorize even a new command."""


def rolling_pose(vx,vy,fx,fy,air,dt):
    """Both ends require a live, forward roll or an already settled car."""
    speed=math.hypot(vx,vy)
    return (not air and 0<dt<NEUTRAL_AFTER and .94<=math.hypot(fx,fy)<=1.02
            and (speed<=.20 or vx*fx+vy*fy>=.94*speed
                 and abs(vx*fy-vy*fx)<=max(.6,.16*speed)))


def require_destination(fields, xyz):
    """Both owners must see the exact tap-time pin, including explicit roam."""
    if len(fields) != TRIP_FIELDS or fields[0] != fields[-1]:
        raise ValueError("incomplete trip request")
    pin = tuple(map(float, fields[8:11]))
    if not all(map(math.isfinite, pin)) or pin != tuple(map(float, xyz)):
        raise ValueError("destination changed before arm")


def read_frame(retry=True, *, live=False):
    with FRAME.open('rb',buffering=0) as f:
        # A newer write must never lend its timestamp to an older read.
        before = os.fstat(f.fileno()).st_mtime_ns
        # In-place writes avoid the truncate gap, but concurrent reads
        # can tear. Require matching snapshots, even across optional fields.
        raw = f.read(1024)
        if raw and not raw.startswith(b'OFF'):
            for _ in range(12):
                f.seek(0)
                sample = f.read(1024)
                if sample == raw and len(raw) < 1024:
                    break
                if not sample or sample.startswith(b'OFF'):
                    raise ValueError("observer revoked during read")
                raw = sample
            else:
                raise ValueError("unstable observer snapshot")
        raw = raw.decode()
        stamp = before / 1e9
    if not raw:
        if retry:
            # CET truncates before writing. Never retry an OFF frame.
            time.sleep(.0005)
            return read_frame(False,live=live)
        if timing and live:
            timing("empty")
        return None
    a = raw.split()
    age=time.time()-stamp
    valid_size=len(a)==25 or (len(a)==26 and a[24] in ('1','2','3','4','5','6'))
    if (not valid_size or a[0]!=a[-1] or not a[0].isdigit() or
            not all(math.isfinite(float(x)) for x in a[3:-1]) or
            not 0<float(a[4])<LEASE_LIMIT or not -.01<=age<LEASE_LIMIT):
        raise ValueError(f"invalid vehicle or expired observer {age:.3f}s ({len(a)})")
    if timing and live and age>=NEUTRAL_AFTER:
        timing("stale",a[0],age)
    if age >= (NEUTRAL_AFTER if live else .30):
        raise StaleFrame(f"stale observer {age:.3f}s")
    return a


def require_plant(token,frame):
    # Pin the same authority before arming and before every pad event.
    if isinstance(token,bytes):
        token=token.decode('ascii')
    expects_street=token.removesuffix('-roll').endswith('-street')
    observed=len(frame)==26 and frame[24]=='6'
    expected=os.environ.get('SILVERHAND_PHYSICS')
    if expected and expected!=('street' if expects_street else 'standard'):
        raise ValueError('trip does not match configured physics')
    if observed!=expects_street:
        raise ValueError('vehicle physics ownership changed')
