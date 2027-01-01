"""Closed-loop synthetic tracks and delayed pad model, never gameplay credit."""
import math
from collections import deque
from types import SimpleNamespace
from pilot import Pilot
from path import Path
from corridor import Row
from traffic import Actor


def simulate(actors=(),edge=None,delay=.27,seconds=23,show=False,road=None,pose=None,plant=None):
    road=road or Path([0j,145+0j],24)
    pilot=Pilot(road,road.end,24)
    c=pilot.c
    w=c.world
    dt=.033
    pos=pose[0] if pose else road.p[0]
    f=pose[1] if pose else road.f[0]
    v=t=0.
    cmds=deque([(0,0,0,1)]*round(delay/dt))
    def update(s,i,scan):
        if s.seq%4!=1:
            return False
        w.seq=c.last_scan=c.ready=s.seq
        w.stamp=s.t
        w.tracks={key:Actor(q+u*t,u,1,0,False,t,.04) for key,(q,u) in enumerate(actors)
                  if abs(q+u*t-pos)<90}
        w.observed=set(w.tracks)
        for j in range(i+1,min(i+87,road.end)+1,3):
            c.rows[j]=Row(j,t,[(0 if not edge or edge(j,k) else -999,0) for k in range(-4,5)])
        c.rows[road.end]=Row(road.end,t,[(0,0)]*9)
        return True
    c.update=update
    scan=[1]+[100]*24
    clearance=99
    peak=0
    first=None
    for seq in range(1,round(seconds/dt)):
        t+=dt
        steer,gas,brake,hand=cmds.popleft()
        if plant is None:
            v=max(0,v+dt*(7*gas-10*brake-6*hand-.012*v))
            k=-math.copysign((max(0,abs(steer)-.36)/.64)**(1/.55)*min(.2,.216-.003*v),steer)
            f*=complex(math.cos(k*v*dt),math.sin(k*v*dt))
            vel=v*f
        else:
            f,vel=plant(f,dt,steer,gas,brake,hand)
            v=abs(vel)
        peak=max(peak,v)
        pos+=vel*dt
        s=SimpleNamespace(seq=seq,t=t,x=pos.real,y=pos.imag,z=.42,fx=f.real,fy=f.imag,
                          fz=0,planar=v,speed=(vel/f).real,vx=vel.real,vy=vel.imag,brake=brake,dt=dt,gz=0,
                          centered=int(abs(steer)<.05),mass=1800,gas=gas,air=0,hp=100,assist=0)
        for q,u in actors:
            local=(q+u*t-pos)/f
            clearance=min(clearance,max(abs(local.real)-5.4,abs(local.imag)-2.31))
        try:
            cmd=pilot(s,s,scan)
        except ValueError as exc:
            return str(exc),t,pos,clearance,peak
        if show and seq%10==1:
            print(round(t,2),round(v,2),round(pos.real,1),round(pos.imag,2),cmd[-1])
        if cmd[-1]=='arrived':
            return 'arrived',t,pos,clearance,peak
        cmds.append(cmd[:4])
    return 'timeout',t,pos,clearance,peak


if __name__=='__main__':
    for objects in ([],[(27,0)],[(27,0),(42,0),(57,0)],[(32,2)],[(36,0),(36+4j,0),(36-4j,0)]):
        print(objects,simulate(objects))
