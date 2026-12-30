"""Frame protocol shared by portable driver and optional Linux actuator."""
import math
import os
from pathlib import Path
import time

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


def require_destination(fields, xyz):
    """Both owners must see the exact tap-time pin, including explicit roam."""
    if len(fields) != TRIP_FIELDS or fields[0] != fields[-1]:
        raise ValueError("incomplete trip request")
    pin = tuple(map(float, fields[8:11]))
    if not all(map(math.isfinite, pin)) or pin != tuple(map(float, xyz)):
        raise ValueError("destination changed before arm")


def read_frame(retry=True, *, live=False):
    with FRAME.open() as f:
        raw = f.read()
        stamp = os.fstat(f.fileno()).st_mtime
    if not raw:
        if retry:
            # CET truncates before writing. Never retry an OFF frame.
            time.sleep(.0005)
            return read_frame(False,live=live)
        return None
    a = raw.split()
    age=time.time()-stamp
    valid_size=len(a)==25 or (len(a)==26 and a[24] in ('1','2','3','4'))
    if (not valid_size or a[0]!=a[-1] or not a[0].isdigit() or
            not all(math.isfinite(float(x)) for x in a[3:-1]) or
            not 0<float(a[4])<LEASE_LIMIT or not -.01<=age<LEASE_LIMIT):
        raise ValueError(f"invalid vehicle or expired observer {age:.3f}s ({len(a)})")
    if age >= (NEUTRAL_AFTER if live else .30):
        raise StaleFrame(f"stale observer {age:.3f}s")
    return a
