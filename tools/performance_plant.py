# SPDX-License-Identifier: MIT
"""Offline RC1 Street simulation. No game access, controller writes or native contacts.

Build the optional library using Vehicle Dynamics tests/performance_plant.sh.
The axle code and Jolt powertrain are shared. Only planar integration is fitted.
Replay initializes pose and velocity once per file. No subsequent pose corrections.
"""
import argparse
import cmath
import csv
import ctypes as c
from dataclasses import asdict,dataclass,replace
import json
import math
from pathlib import Path
from statistics import mean,median
from concurrent.futures import ProcessPoolExecutor
from dynamics_screen import Hoon

@dataclass(frozen=True)
class Chassis:
    inertia:float=1.82      # Izz / mass, square metres
    drag:float=.012         # planar drag / second
    yaw_drag:float=0.       # angular drag / second
    rolling:float=0.        # low-speed rolling losses, m/s²
    lag:float=0.            # fraction of one callback between impulse and observation
    hand_drag:float=0.      # extra observed deceleration under handbrake, m/s²

    quadratic:float=0.      # high-speed drag / metre

def pad(steer,rt,lt,hand):
    """Host output quantization, followed by the same dead zones as the plugin."""
    if not (-1<=steer<=1 and 0<=rt<=1 and 0<=lt<=1 and hand in (0,1)):
        raise ValueError('invalid pad command')
    stick=-round(steer*32767)/32767
    x=max(0,(abs(stick)-.13)/.87)
    def trigger(t):return max(0,round(t*255)-12)/243
    return math.copysign(x*(.68+.32*x),stick),trigger(rt),trigger(lt),int(hand)

class Street(Hoon):
    def __init__(self,path,chassis,*,legacy=False):
        super().__init__(path,1)
        self.chassis=chassis
        self.legacy=legacy
        self.dll.svd_hoon_reset.argtypes=[c.c_void_p]
        self.dll.svd_hoon_reset.restype=None
        self.reset()

    def reset(self):
        if self.legacy:
            self.close()
            self.ctx=self.dll.svd_new(1)
        else:
            self.dll.svd_hoon_reset(self.ctx)
        self.pos,self.f,self.vel,self.yaw=0j,1+0j,0j,0.
        self.previous=(0j,0.)

    def forces(self,u,v,yaw,dt,lock,gas,brake,hand):
        if not self.dll.svd_step(self.ctx,u,v,yaw,dt,lock,gas,brake,int(hand),self.frame):
            raise ValueError('Street model envelope')
        x,y,moment=self.frame
        return complex(x,y),moment-(0 if self.legacy else .01*y)

    def step(self,dt,command,*,raw=False,force_dt=None):
        """Update the approximation from an ordinary command. No tactical input."""
        cfg=self.chassis
        u=self.vel/self.f
        inputs=command if raw else pad(*command)
        force,moment=self.forces(u.real,u.imag,self.yaw,min(force_dt or dt,.075),*inputs)
        # Actual event integrals use the plugin's capped callback dt.
        impulse_dt=min(force_dt or dt,.075)
        dv=force*self.f*impulse_dt
        dw=moment*impulse_dt/cfg.inertia
        prior_v,prior_w=self.previous
        self.previous=dv,dw
        lag=cfg.lag
        v=self.vel
        loss=cfg.rolling+cfg.hand_drag*inputs[3]
        blend=min(1.,max(0.,(abs(v)-12.)/3.)) if cfg.quadratic else 0.
        drag=cfg.drag*(1-blend)+cfg.quadratic*abs(v)*blend
        self.vel=v*max(0.,1-dt*(drag+loss/max(abs(v),.02)))+dv*(1-lag)+prior_v*lag
        self.yaw=self.yaw*(1-dt*cfg.yaw_drag)+dw*(1-lag)+prior_w*lag
        self.f*=cmath.exp(1j*self.yaw*dt)
        self.pos+=self.vel*dt

@dataclass(frozen=True)
class Record:
    t:float
    dt:float
    body:complex
    yaw:float
    inputs:tuple
    pos:complex
    f:complex
    force:complex

def load(path,limit=None):
    run=[]
    with path.open() as f:
        for a in csv.reader(f):
            if limit and len(run)>=limit:break
            if len(a)!=35 or a[2]!='Hoon':raise ValueError(path)
            x=[float(v) if i!=2 else 0 for i,v in enumerate(a)]
            if not all(map(math.isfinite,x)):raise ValueError(path)
            run.append(Record(x[0],x[1],complex(x[3],x[4]),x[5],tuple(x[6:10]),
                              complex(x[27],x[28]),complex(x[30],x[31]),
                              complex(x[22]+x[24],x[23]+x[25])))
    if len(run)<8 or not all(0<b.t-a.t<=.15 for a,b in zip(run,run[1:])):
        raise ValueError(f'Incomplete or stale recording {path}')
    return run

def rollout(car,run):
    car.reset()
    init=run[0]
    car.pos,car.f,car.vel,car.yaw=init.pos,init.f/abs(init.f),init.body*init.f,init.yaw
    pos=[];vel=[];yaw=[];head=[]
    for a,b in zip(run,run[1:]):
        car.step(b.t-a.t,a.inputs,raw=True,force_dt=a.dt)
        pos.append(abs(car.pos-b.pos))
        vel.append(abs(car.vel-b.body*b.f))
        yaw.append(abs(car.yaw-b.yaw))
        head.append(abs(cmath.phase(car.f/b.f)))
    return dict(path_m=mean(pos),end_m=pos[-1],velocity_mps=mean(vel),yaw_rps=mean(yaw),
                heading_deg=math.degrees(mean(head)))

def replay(car,run):
    car.reset()
    errors=[]
    for r in run:
        force,_=car.forces(r.body.real,r.body.imag,r.yaw,r.dt,*r.inputs)
        errors.append(abs(force-r.force))
    return mean(errors),max(errors)

TRAIN=('Fleet/practice02-Hoon-brake','Fleet/practice03-Hoon-reverse',
       'Fleet/practice04-Hoon-turn','Fleet/practice05-Hoon-release')
HELD=('Fleet/practice06-Hoon-slalom','street_1-Hoon-corner','street_2-Hoon-weave','street_2')

def init_pool(lib,raw):
    global model,training
    model=Street(lib,Chassis())
    training=[load(raw/(f+'.csv')) for f in TRAIN]

def objective(cfg):
    model.chassis=cfg
    errors=[]
    for run in training:
        r=rollout(model,run)
        errors.append(r['path_m']+.5*r['velocity_mps']+2*r['yaw_rps']+.02*r['heading_deg'])
    return mean(errors)

def calibrate(lib,raw,workers):
    if not 1<=workers<=4:raise ValueError('Select 1 to 4 workers')
    lo=Chassis(.9,0,0,0,0,0)
    hi=Chassis(3.6,.12,.8,.6,1,6)
    step=Chassis(.4,.026,.12,.1,.25,1)
    cfg=Chassis()
    with ProcessPoolExecutor(workers,initializer=init_pool,initargs=(lib,raw)) as pool:
        for k in (1.,.5,.25,.125):
            for name,v in asdict(step).items():
                if not v:continue
                tests=[cfg]
                for i in (-3,-2,-1,1,2,3):
                    val=getattr(cfg,name)+i*v*k
                    if getattr(lo,name)<=val<=getattr(hi,name):
                        tests.append(replace(cfg,**{name:val}))
                losses=list(pool.map(objective,tests))
                cfg=tests[losses.index(min(losses))]
    return cfg

def coast_calibration(raw):
    # Use ONLY the first straight from an earlier flat layout. This run
    # later hit a structure. Truncate before the first bend or incident.
    # Average across a full second to limit event scheduling error.
    run=load(raw/'street_one.samples',331)
    terms=[]
    for i in range(0,len(run)-30,30):
        frames=run[i:i+30]
        v0=frames[0].body.real
        v1=run[i+30].body.real
        if min(v0,v1)<15 or max(abs(r.yaw) for r in frames)>.05:continue
        integral=sum(r.force.real*r.dt for r in frames)
        squared=sum(r.body.real**2*(b.t-r.t) for r,b in zip(frames,run[i+1:i+31]))
        terms.append((integral+v0-v1)/squared)
    if len(terms)<6 or not 0<median(terms)<.01:raise ValueError('inconsistent coast data')
    return median(terms),len(terms)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('library',type=Path)
    p.add_argument('raw',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--workers',type=int,default=3)
    args=p.parse_args()
    args.output.mkdir()
    cfg=calibrate(args.library,args.raw,args.workers)
    print('Fitted',cfg)
    coefficient,n=coast_calibration(args.raw)
    extended=replace(cfg,quadratic=coefficient)
    print('Coast coefficient',coefficient,'windows',n)
    (args.output/'high_speed.json').write_text(json.dumps(asdict(extended),indent=2)+'\n')
    (args.output/'fit.json').write_text(json.dumps(asdict(cfg),indent=2)+'\n')
    with (args.output/'calibration.csv').open('w') as f:
        writer=None
        for group,paths in [('train',TRAIN),('held',HELD),('external',('street_two.samples',))]:
            for stem in paths:
                run=load(args.raw/(stem if stem.endswith('.samples') else stem+'.csv'))
                for name,settings,old in [('original',Chassis(),True),('fitted',cfg,False),('extended',extended,False)]:
                    car=Street(args.library,settings,legacy=old)
                    try:
                        mae,peak=replay(car,run)
                        row=dict(split=group,clip=Path(stem).name,model=name,frames=len(run),
                                 seconds=run[-1].t-run[0].t,
                                 force_mae=mae,force_peak=peak,**rollout(car,run))
                        if writer is None:
                            writer=csv.DictWriter(f,fieldnames=row)
                            writer.writeheader()
                        writer.writerow(row)
                        if group=='external':
                            lead=run[:601]
                            head_error,head_peak=replay(car,lead)
                            writer.writerow(dict(row,clip='street_two_first601',frames=len(lead),
                                                 seconds=lead[-1].t-lead[0].t,force_mae=head_error,
                                                 force_peak=head_peak,**rollout(car,lead)))
                        print(group,stem,name,'force',round(mae,6),'path',round(row['path_m'],3),
                              'vel',round(row['velocity_mps'],3),'yaw',round(row['yaw_rps'],3))
                    finally:car.close()

if __name__=='__main__':main()
