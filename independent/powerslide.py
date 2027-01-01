"""Turn-relative Hoon controls. Positive world yaw is left. Positive stick is right."""
from dataclasses import dataclass, replace
from math import pi, exp, copysign
from cmath import phase


@dataclass(frozen=True)
class Turn:
    degrees: float
    entry: float
    lead: float
    duration: float
    steer: float
    release: float
    sustain: float
    counter: float
    pickup: float
    tighten: float = 0.


# Only the quarter turn is eligible for a road trial. The other programs
# remain for simulation and dedicated practice.
QUARTER = Turn(90,13,9,.29,.79,.62,.33,.86,.44)
HAIRPIN = Turn(180,12,10,.33,.79,.62,.33,.86,.44)
SWEEP = Turn(45,16,4,.22,.78,.48,.33,.82,.44)

# (station, forward, inward) on the measured quarter turn, in metres.
# Require the chosen road to agree with the whole template at entry.
PATH = ((0,0,0),(3,3.25,.05),(6,6.27,.33),(10,9.56,1.42),
        (13,11.97,3.22),(16,13.74,5.67),(20,15.07,9.13),
        (23,15.50,12.43),(26,15.51,15.94),(29,15.44,18.38))


def quarter_side(road,i,s):
    if i+36>road.end:
        return 0
    forward=complex(s.fx,s.fy)
    angle=phase(road.f[i+29]/forward)
    if not 1.42<=abs(angle)<=1.72:
        return 0
    side=1 if angle>0 else -1
    # Reject a switchback, a turn already under way or a second apex.
    if (abs(road.k[i])>.026 or any(not -.006<=side*k<=.125 for k in road.k[i:i+30])
            or any(abs(k)>.018 for k in road.k[i+30:i+37])):
        return 0
    origin=complex(s.x,s.y)
    for j,x,y in PATH:
        if abs(road.p[i+j]-origin-forward*complex(x,side*y))>1.4:
            return 0
    return side


def fit_turn(spec,speed,angle):
    """Small variations around a measured entry. Angles in radians."""
    excess=max(-1.,min(1.,speed-spec.entry))
    return replace(spec,degrees=abs(angle)*180/pi,
                   release=spec.release+.045*excess,
                   duration=spec.duration-.015*excess)


class Sequence:
    def __init__(self, spec, first, side):
        self.spec=spec
        self.start=first
        self.last=first
        self.side=side
        self.state='approach'
        self.arc=self.yaw=self.slip=self.held=self.longest=self.overshoot=0.
        self.enter=self.done=self.loose=None
        self.target=spec.degrees*pi/180
        self.abort=None
        self.rate=0.
        self.settle=None
        self.caught=False

    def step(self,s,remaining):
        c=self.spec
        dt=s.t-self.last.t
        f=complex(s.fx,s.fy)
        left=self.side
        h=left*phase(f/complex(self.last.fx,self.last.fy))
        self.arc+=h
        self.yaw=h/max(.001,dt)
        self.rate+=(self.yaw-self.rate)*(1-exp(-max(0.,dt)/.116))
        self.last=s
        self.slip=-left*phase(complex(s.vx,s.vy)/f)
        error=self.target-self.arc
        self.overshoot=max(self.overshoot,-error)
        if self.state=='approach':
            if remaining>c.lead:return 0.,min(1.,max(0.,.45+(c.entry-s.planar)*.25)),0,0
            self.enter=s
            self.state='initiate'
        t=s.t-self.enter.t
        if s.air or s.hp<self.start.hp or dt>.084 or abs(self.slip)>1.15 or abs(self.yaw)>2.75 or error<-.65 or t>5:
            self.abort='unstable'
            self.state='abort'
        if self.state=='abort':return 0,0,.65,0
        self.held=self.held+dt if .16<=self.slip<.85 and self.yaw>.12 else 0
        self.longest=max(self.held,self.longest)
        if self.state=='initiate' and t<c.duration and error>c.release and self.slip<.60:
            return -left*c.steer,1.,0,1
        if self.state=='initiate':
            self.loose=s.t
            self.state='stabilize'
        if self.state=='stabilize' and s.t-self.loose>.12:
            self.state='sustain'
        # On recorded Hoon U-turns an individual noisy sample crossed
        # 2 rad/s as much as 80 degrees early. Keep the raw spin veto,
        # but estimate turn-out from filtered yaw and the velocity vector.
        runout=max(.22,min(.93,c.release+.32*(self.rate-1.45)+.28*(self.slip-.12)))
        if error<=runout or self.slip>.62 or self.rate>2.20:
            self.state='recover'
        if self.state=='recover':
            settled=abs(self.rate)<.22 and abs(self.yaw)<.32 and abs(self.slip)<.08
            if settled and abs(error)<.095:
                if self.settle is None:self.settle=s.t
                if s.t-self.settle>.082:self.done=s
            else:
                self.settle=None
            # Catch rotational momentum, then trim incomplete rotation.
            # Never reapply the handbrake after the initiating pulse.
            steer=0.
            if self.rate>.48 and (error<.05 or self.slip>.42) and not self.caught:
                steer=left*c.counter
            elif self.rate<.42:
                self.caught=True
                if abs(error)>.068 and abs(self.slip)<.16:
                    # The virtual stick has a central dead zone.
                    # Only trim while still short of predicted turn-out.
                    trim=error-.25*self.rate
                    if abs(trim)>.048:
                        steer=-left*copysign(min(.61,.36+.82*abs(trim)),trim)
            gas=c.sustain
            if (s.t-self.loose>c.pickup and abs(self.slip)<.21
                    and abs(error)<.30 and abs(self.rate)<1.25):
                gas=1. if abs(error)<.13 else min(.58,c.sustain+.13)
            return steer,gas,0,0
        # Grip comes back after handbrake release. A compact practice
        # turn may tighten while the car is still short of turn-out.
        # Taper the extra steering as yaw or sideslip builds.
        reserve=min(1.,max(0.,(1.84-self.rate)*3.),max(0.,(.32-self.slip)*6.))
        stick=c.steer+max(0.,min(.05,c.tighten-c.steer))*reserve
        return -left*stick,c.sustain,0,0
