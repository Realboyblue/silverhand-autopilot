"""Vehicle response measured within a trip. Distances in m, speed in m/s.

These routines propose inputs and paths. The road planner still owns the
swept-body, support, actor, stop, handover and destination checks.
"""
from collections import deque
from math import copysign, sqrt
from statistics import median


class Response:
    """Treat every vehicle, handling change and observer reset separately."""
    def __init__(self):
        self.key=None
        self.braking=None
        self.brake_cap=None
        self.samples=deque(maxlen=16)
        self.stable=None
        self.load=0.
        self.forecast=0.
        self.heave=0.
        self.previous=None

    def observe(self,s,yaw,slip,stick):
        key=(s.epoch,s.car,s.mass,s.assist)
        old=self.previous
        if (key!=self.key or old is None or s.seq!=old.seq+1 or s.hp!=old.hp or
                not 0<s.t-old.t<=.065 or s.air or old.air or abs(s.fz)>.09):
            self.__init__()
            self.key=key
            self.previous=s
            return
        dt=s.t-old.t
        self.previous=s
        speed=s.planar
        self.heave=max(abs(s.vz-s.speed*s.fz),self.heave*max(0.,1-5*dt))
        self.load=speed*abs(yaw)
        self.forecast=slip
        if speed<5 or self.heave>.8:
            self.braking=self.stable=None
            return
        # A sustained service brake window, never the pressure ramp or
        # the first derivative after a queued impulse.
        if (s.brake>=.88 and s.gas<=.02 and abs(yaw)<.18 and abs(stick)<.46
                and abs(s.fz)<.05 and abs(slip)<.05):
            if self.braking is None:
                self.braking=s
            elif s.t-self.braking.t>=.22:
                decel=(self.braking.planar-speed)/(s.t-self.braking.t)
                self.brake_cap=min(self.brake_cap or 7.1,max(3.8,decel))
                self.braking=s
        else:
            self.braking=None
        if speed<8 or s.brake>.05 or s.gear<1:
            self.stable=None
            return
        if self.stable:
            prev,cmd,prior=self.stable
            growing=(slip-prior)/(s.t-prev.t)
            self.forecast=slip+max(-.08,min(.08,.13*growing))
        # Fit the inverse of the host's steering curve only on steady
        # turns after the stick and wheel have had time to agree.
        if (s.centered or not .49<=abs(stick)<=.8 or yaw*stick>=0 or
                abs(slip)>.05 or not 1.6<=self.load<=7):
            self.stable=None
        elif not self.stable or abs(stick-cmd)>.04 or abs(speed-prev.planar)>1.2:
            self.stable=(s,stick,slip)
        elif s.t-prev.t>=.21:
            gain=abs(yaw)/speed/((abs(stick)-.36)/.64)**(1/.55)
            if .05<gain<.36:
                self.samples.append((speed,gain))
            self.stable=(s,stick,slip)

    def steering(self,speed,nominal):
        local=[g for v,g in self.samples if abs(speed-v)<4]
        if len(local)<3:
            return nominal
        # Steering response is not proof of grip. No increase to curve caps.
        return nominal+max(-.12*nominal,min(.12*nominal,.4*(median(local)-nominal)))

    def shift(self,v,delta,drift,lateral):
        """Quintic lane change. Include the initial lateral velocity.

        A 10u³−15u⁴+6u⁵ quintic has peak second derivative 10/√3.
        The fit accounts for observed steering response and road loading.
        """
        nominal=max(.09,min(.2,.216-.003*v))
        ratio=min(1.,self.steering(v,nominal)/nominal)
        available=min(6.4,lateral)*ratio-min(self.load,3.)-.65*self.heave
        if available<2 or self.heave>.6 or abs(self.forecast)>.055:
            return None
        return max(11.,1.12*v,sqrt(5.78*delta/.108),
                   v*sqrt(5.78*(delta+abs(drift)*v*.75)/available))

    def exit_power(self,demand,slip,yaw):
        """Limit drive while the tail grows or the suspension unloads."""
        if demand<=0:
            return demand
        if self.heave>.65:
            demand=min(demand,max(.16,1.-(self.heave-.65)*1.2))
        if slip*yaw>0 and abs(slip)>.07:
            demand=min(demand,max(.12,1.-5.*(max(abs(slip),abs(self.forecast))-.07)))
        return demand


def recovery(stick,slip,yaw):
    if yaw*slip<=0 or abs(slip)<.08:
        return stick
    unwind=min(1.,(abs(slip)-.08)*6.)
    counter=copysign(min(.83,.34+.95*abs(slip)),slip)
    return stick+unwind*(counter-stick)


def kerb_speed(heave):
    # Only after verification of the connected strip and measured bevel.
    return max(2.,4.-2.*max(0.,heave-.28))
