# SPDX-License-Identifier: MIT
"""Isolated Breakwater exercises. No actuator, spawning or world writes."""
import bisect
import cmath
import hashlib
import json
import math
from pathlib import Path
from performance import Performance
from transport import FRAME

LINE='b66eee5f5f5ff7217e8ec674249bd049522acf705d6983fbcf7665cddc72c144'
APRON=complex(-2484,457)
CENTRE=complex(-2484,538)
GATE=CENTRE+63.36j


def north_rise(s):
    """Breakwater 2eb689b north straight. Compare actual altitude to the surface."""
    d=s.y-CENTRE.imag-100
    return 5*math.sin(math.pi*d/380)**2 if 0<d<380 else 0.


def point(s):return complex(s.x,s.y)


def angle(s):return complex(s.fx,s.fy)


def clear(s,record):
    """Any nearby actor vetoes a closed-course run, even outside our lane."""
    a=record.split()
    if len(a)>=26 and a[-3]=='gap':a=a[:-3]
    if len(a)<23 or (len(a)-23)%10 or not 0<=s.seq-int(a[0])<=5 or not 0<=s.t-float(a[1])<=.21:
        return False
    for i in range(23,len(a),10):
        x,y,z=map(float,a[i+1:i+4])
        if not all(map(math.isfinite,(x,y,z))):return False
        if abs(z-s.z)<4 and math.hypot(x-s.x,y-s.y)<max(26,s.planar*2.5):
            return False
    return True


class Line:
    """Cyclic arc length with continuous progress across the finish gate."""
    def __init__(self,raw):
        self.p=raw+[raw[0]]
        self.d=[0.]
        for a,b in zip(self.p,self.p[1:]):
            if not 0<abs(a-b)<3:raise ValueError('discontinuous loop')
            self.d.append(self.d[-1]+abs(a-b))
        self.length=self.d[-1]
        # Precompute curvature and conservative braking targets off the live tick.
        self.n=math.ceil(self.length)
        self.k=[cmath.phase((self.at(x+10)-self.at(x))/(self.at(x)-self.at(x-10)))/10
                for x in range(self.n)]
        self.limit=[min(30.,min(math.sqrt(4.6/max(.001,abs(self.k[(x+j)%self.n]))+
                                              8*max(0,j-12)) for j in range(0,130,5)))
                    for x in range(self.n)]

    @classmethod
    def read(cls,path):
        blob=Path(path).read_bytes()
        if hashlib.sha256(blob).hexdigest()!=LINE:raise ValueError('unverified circuit')
        return cls([complex(*p)for p in json.loads(blob)])

    def at(self,s):
        if s<0:return self.p[0]+1j*s
        s%=self.length
        i=bisect.bisect_right(self.d,s)-1
        return self.p[i]+(self.p[i+1]-self.p[i])*((s-self.d[i])/(self.d[i+1]-self.d[i]))

    def apex(self,s):
        if s<0:return self.at(s)
        i=int(s%self.length)
        # Turn in from the outside, clip the inside and unwind into the exit.
        bend=self.k[i]-.5*(self.k[(i-32)%self.n]+self.k[(i+32)%self.n])
        d=self.at(s+3)-self.at(s-3)
        return self.at(s)+1j*d/abs(d)*max(-1.15,min(1.15,70*bend))


class Course:
    hill_hold=False
    physical_stop=None
    event='drive'
    driver=None
    completed=False
    def __init__(self,kind,s,*,line=None,side=1,count=3,world=None,flat=False):
        if (s.planar>.15 or s.mass!=1800 or s.hp<50 or s.air or s.assist not in (0,6) or
                not 23.8<s.z<25.5 or not 1<=count<=3):
            raise ValueError('park a Hoon on the pad')
        if kind not in (*Performance.kinds,'circuit','stage'):
            raise ValueError('unknown exercise')
        self.world=world or (lambda:FRAME.with_name('world').read_text())
        self.kind,self.line,self.side,self.count=kind,line,side,count
        self.s0=self.last=s
        self.pos=s.y-GATE.imag
        self.fault=None
        self.stopping=None
        self.entry=None
        self.trial=None
        self.ready=0
        self.result=None
        self.gates=[]
        self.apron=abs(point(s)-APRON)<1.3 and s.fy>.995
        self.circuit=kind=='circuit'
        if kind in ('drift_slalom','pace_slalom') and s.assist!=6:raise ValueError('requires Street')
        self.runway=kind in ('slalom','drift_slalom','pace_slalom','avoid')
        self.height=north_rise if self.runway and not flat else None
        if self.runway and not self.apron:raise ValueError('runway requires the start gate')
        if self.circuit:
            if line is None or not self.apron:raise ValueError('start at rental gate')
            self.end=count*line.length
        elif not self.apron:
            p=point(s)-CENTRE
            if not (-35<p.real<8 and -32<p.imag<21):raise ValueError('outside practice box')

    def begin(self,s):
        self.entry=s.seq
        if self.kind=='stage':self.fault='stage';return
        self.trial=Performance(self.kind,s,side=self.side,count=self.count,elevation=self.height)

    def interrupt(self,s):
        # Discard the derivative across an output gap. A long unobserved
        # manoeuvre can no longer be called a controlled slide.
        # The pad is already neutral, discards queued output and requires
        # two fresh proposals. Re-observe on a bounded gap. Never continue
        # after an invalid lease, discontinuous position or a lost slide.
        dt=s.t-self.last.t
        if (not 0<dt<=.15 or s.air or s.hp<self.last.hp-.01 or
                abs(point(s)-point(self.last))>.4+dt*max(s.planar,self.last.planar)
                or abs(cmath.phase(angle(s)/angle(self.last)))>.32):
            self.fault='interrupted'
        self.last=s

    def can_survey(self,s):return False
    def park_interrupted(self):self.stopping=None

    def stop(self,s):
        if s.planar>.14:
            self.stopping=None
            if s.speed>1.75:return 0.,0.,.83,0,'braking'
        elif self.stopping is None:self.stopping=s.t
        elif s.t-self.stopping>.55:
            self.result='fail' if self.fault and self.fault!='stage' else 'complete'
            return 0.,0.,0.,0,'settled'
        return 0.,0.,0.,1,'hold'

    def tick(self,s,first,scan,elapsed):
        if s.assist!=first.assist or (s.epoch,s.car)!=(first.epoch,first.car) or (s.gx,s.gy,s.gz)!=(first.gx,first.gy,first.gz):
            raise ValueError('ownership lost')
        if s.hp<first.hp-.01 or s.air or s.planar>36 or not 23.35<s.z<30.75:
            self.fault='vehicle'
        if not clear(s,self.world()):self.fault='occupancy'
        if elapsed>(self.count*155+24 if self.circuit else 100):self.fault='deadline'
        if self.fault:return self.stop(s)
        prior=self.last
        self.last=s
        if not self.circuit and not self.apron and self.trial is None:
            if s.planar>.15:raise ValueError('unstable start')
            self.ready+=1
            if self.ready<4:return 0.,0.,0.,0,'standby'
            self.begin(s)
            if self.fault:return self.stop(s)
        if self.trial:
            p=point(s)-CENTRE
            # Keep the east obstacles, north garages and wall margins clear.
            if not ((self.runway and abs(p.real)<5.8 and 40<p.imag<300) or
                    (not self.runway and -55<p.real<17 and -55<p.imag<43)):
                self.fault='pad boundary'
                return self.stop(s)
            cmd=self.trial.step(s)
            if self.trial.done:
                self.fault=self.trial.failure
                self.result='fail' if self.fault else 'complete'
                return 0.,0.,0.,0,'settled'
            return cmd
        if self.circuit:
            line=self.line
            prev=self.pos
            self.pos=min((prev+i*.25 for i in range(-5,45)),key=lambda m:abs(point(s)-line.at(m)))
            if self.pos>=len(self.gates)*line.length:
                self.gates.append((s.seq,s.t))
                print('circuit gate',len(self.gates)-1,s.seq,s.t,flush=True)
            err=abs(point(s)-line.at(self.pos))
            if err>5.6 or (elapsed>7 and s.planar<.65 and self.pos<self.end-8):
                self.fault='track limits'
            if self.fault or len(self.gates)>self.count:return self.stop(s)
            goal=line.apex(self.pos+min(25,max(9,5+.72*s.planar)))
            target=line.limit[int(self.pos%line.length)] if self.pos>=0 else 17
            if self.end-self.pos<85:target=min(target,13.)
            if self.end-self.pos<10:target=min(target,8.)
        else:
            d=CENTRE.imag+(73 if self.runway else 0)-s.y
            if abs(s.x-CENTRE.real)>4 or d>(156 if self.runway else 83) or d<0:self.fault='apron'
            if self.fault:return self.stop(s)
            if d<=9:
                self.begin(s)
                if self.fault:return self.stop(s)
                return self.trial.step(s)
            goal=complex(CENTRE.real,s.y+10)
            target=min(12,math.sqrt(6.*(d-9)+1.))
            if d<21:target=min(target,3.)
        f=angle(s)
        yaw=cmath.phase(f/angle(prior))/max(.012,s.t-prior.t)
        slip=cmath.phase(complex(s.vx,s.vy)/f) if s.planar>1 else 0.
        heading=cmath.phase((goal-point(s))/f)
        if abs(heading)>1.22 or abs(slip)>.88:
            self.fault='heading'
            return self.stop(s)
        turn=heading-.22*yaw-.30*slip
        # Gamepad, normalized right positive. No steering or grip write.
        steer=-math.copysign(min(1,.16+abs(turn)*3.8),turn) if abs(turn)>.009 else 0.
        return steer,min(1,max(0,(target-s.planar)*.60)),min(.9,max(0,(s.planar-target-.55)*.45)),0,'line'
