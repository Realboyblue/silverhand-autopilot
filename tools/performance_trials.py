# SPDX-License-Identifier: MIT
"""Disarmed manoeuvre trials. The controller sees only ordinary vehicle observations."""
import argparse
import csv
import cmath
import json
import math
from collections import deque
from pathlib import Path
from dataclasses import asdict
from performance_plant import Chassis,Street,pad
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'solo'))
from drive import State
from performance import Performance

from performance_score import Sample,slides,evaluate

def observation(car,seq,t,dt,cmd):
    return State(seq,'1','9009179ULL',t,dt,car.pos.real,car.pos.imag,0.,
                 car.vel.real,car.vel.imag,0.,car.f.real,car.f.imag,0.,100.,
                 cmd[1],cmd[2],1,int(abs(cmd[0])<.13),0,1800.,0.,0.,0.)

def run(lib,fit,kind,*,dt=.033,delay=.10,side=1,count=3,noise=0.,controller=Performance,cadence=None,**opts):
    if cadence is not None:
        cadence=tuple(cadence)
        if not cadence or any(not .005<=v<.15 for v in cadence):
            raise ValueError("Invalid or interrupted Street timing")
        if noise:raise ValueError("Use recorded or synthetic timing separately")
    car=Street(lib,fit)
    try:
        if kind=='recover':
            car.vel=complex(8.,-side*(4.+noise))
            car.yaw=side*1.1
        cmd=(0.,0.,0.,0)
        t=angle=0.
        trace=[]
        queue=deque()
        control=controller(kind,observation(car,0,t,dt,cmd),side=side,count=count,**opts)
        for seq in range(math.ceil(80/dt)):
            step=cadence[seq%len(cadence)] if cadence else dt*(1+noise*math.sin(.73*seq))
            state=observation(car,seq,t,step,cmd)
            steer,gas,brake,hand,phase=control.step(state)
            slip=-cmath.phase(car.vel/car.f) if state.planar>=2 else 0.
            lock,applied_gas,applied_brake,hand_applied=pad(*cmd)
            trace.append(Sample(t,state.x,state.y,angle,state.planar,slip,car.yaw,-lock,applied_gas,applied_brake,hand_applied,phase))
            if control.done:break
            queue.append((t+delay,(steer,gas,brake,hand)))
            while queue and queue[0][0]<=t+1e-8:
                _,cmd=queue.popleft()
            car.step(step,cmd)
            angle+=car.yaw*step
            t+=step
        return trace,control.failure or (None if control.done else 'deadline')
    finally:car.close()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('library',type=Path)
    p.add_argument('config',type=Path)
    p.add_argument('--delay',type=float,default=.10)
    p.add_argument('--dt',type=float,default=.033)
    p.add_argument('--side',type=int,choices=(-1,1),default=1)
    p.add_argument('--kind',choices=Performance.kinds)
    p.add_argument('--params',type=json.loads,default={})
    p.add_argument('--trace',type=Path)
    args=p.parse_args()
    fit=Chassis(**json.loads(args.config.read_text()))
    for kind in [args.kind] if args.kind else Performance.kinds:
        a,reason=run(args.library,fit,kind,dt=args.dt,delay=args.delay,side=args.side,**args.params)
        print(evaluate(kind,a,reason,side=args.side,count=args.params.get('count',3)))
        print(kind,reason or 'settled',round(a[-1].t,2),
              (round(a[-1].x,2),round(a[-1].y,2)),round(math.degrees(a[-1].angle),1),
              'powered arcs',[round(d*angle) for i,j,d,angle in slides(a) if angle>5])
        if args.trace:
            with (args.trace/(kind+'.csv')).open('x') as f:
                w=csv.DictWriter(f,fieldnames=asdict(a[0]))
                w.writeheader();w.writerows(map(asdict,a))

if __name__=='__main__':main()
