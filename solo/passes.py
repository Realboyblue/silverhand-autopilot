"""Retrospective lead crossings in observed world frames. No credit for missing actors."""
from collections import defaultdict
from pathlib import Path
import sys


def crossings(lines):
    seen=defaultdict(list)
    reported=set()
    for line in lines:
        r=line.split()
        if len(r)<26 or r[-3]!='gap' or (len(r)-26)%10:
            continue
        t,x,y,z,fx,fy=map(float,r[1:7])
        f=complex(fx,fy)
        if abs(f)<.9:
            continue
        for i in range(23,len(r)-3,10):
            key=r[i]
            if key in reported:
                continue
            a,b,h,vx,vy,vz,gx,gy,kind=map(float,r[i+1:i+10])
            rel=(complex(a,b)-complex(x,y))/f
            if (kind not in (0,1,3,4) or abs(h-z)>1.8 or abs(rel.imag)>6.6 or
                    (complex(gx,gy)/f).real<.84 or abs(rel.real)>22):
                continue
            track=seen[key]
            if track and t-track[-1][0]>.48:
                track.clear()
            if not track and not (rel.real>=6 and abs(rel.imag)<=3.0):
                continue
            track.append((t,rel,(complex(vx,vy)/f).real))
            if rel.real < -6:
                side=[abs(p.imag) for _,p,_ in track if abs(p.real)<3]
                if side and min(side)>2.25:
                    reported.add(key)
                    # A vehicle can stop between acquisition and the pass.
                    # Count motion only when observed either side of level.
                    speeds=[min(v,w) for (a,p,v),(b,q,w) in zip(track,track[1:])
                            if p.real>0>=q.real and 0<b-a<.22 and
                            max(abs(p.imag),abs(q.imag))<6.2]
                    yield key,track[0][0],t,min(side),max(0.,min(speeds,default=0.))


if __name__=='__main__':
    for arg in sys.argv[1:]:
        with Path(arg).open() as src:
            for key,t0,t1,d,v in crossings(src):
                print(arg,key,*[round(q,2) for q in (t0,t1,d,v)])
