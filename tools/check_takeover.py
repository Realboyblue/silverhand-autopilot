"""Audit a deliberate private keyboard takeover against the host monotonic clock."""
from pathlib import Path
import csv
import json
import math
import sys


def audit(slot, observer):
    press, off, release = [r.split() for r in (slot/'takeover-clock').read_text().splitlines()]
    start, sent, ack, end = map(int, (press[0],press[1],off[0],release[0]))
    if not (start <= sent <= ack < end and [x[-1] for x in (press,off,release)]==['pressed','OFF','released']):
        raise ValueError('invalid event order')
    outputs = []
    for line in (slot/'clock').read_text().splitlines():
        fields = line.split()
        if len(fields)>=2 and fields[1] in ('delivered','uinput'):
            outputs.append(fields)
    before = [r for r in outputs if int(r[0])<start and r[1]=='delivered']
    after = [r for r in outputs if int(r[0])>=start]
    if not before or not after or any(r[1:]!=['uinput','0','0','0','0'] for r in after):
        raise ValueError('missing release or unexpected input')
    with (observer/'authority.csv').open() as f:
        rows = list(csv.reader(f))
    live = [r for r in rows if len(r)>6 and r[4]=='driver']
    if not live or any(r[5:7]!=['street','0'] or r[8:10]!=['jolt-hybrid','street']
                       or r[3]!=live[0][3] for r in live):
        raise ValueError('unconfirmed Street journey')
    if not any(r[0]==before[-1][2] for r in live):
        raise ValueError('missing delivery observation')
    if (observer/'request').read_text().strip()!='OFF':
        raise ValueError('driver still engaged')
    frame=(slot/'takeover-before').read_text().split()
    return dict(active=len(live),last_seq=int(before[-1][2]),
                trigger_sample_kmh=3.6*math.hypot(*map(float,frame[8:10])),
                neutral_ms=(int(after[0][0])-start)/1e6, off_ms=(ack-start)/1e6)


if __name__=='__main__':
    print(json.dumps(audit(*map(Path,sys.argv[1:])),indent=2))
