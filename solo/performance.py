# SPDX-License-Identifier: MIT
"""State-feedback driving proposals for cleared, isolated practice areas.

All measurements are SI. World yaw and side=1 turn left. Positive pad X
steers right. The host retains the lease, traffic veto and course boundary.
No game API, vehicle force, direct input device or privileged command.
"""
from cmath import phase
from math import atan2, cos, exp, hypot, isfinite, pi, remainder, sin, tau


def clamp(x, lo=0., hi=1.):
    return min(hi,max(lo,x))


def unit(a):
    return complex(cos(a),sin(a))


def catch_power(carry,lock,remaining,rate,slip):
    """Fraction of pedal available during the first countersteer, turn-relative."""
    if carry and lock>0 and remaining>0 and .7<rate<2.2 and 0.<slip<.53:
        return carry*clamp(2*(.53-slip),0.,.55)
    return 0.


class Performance:
    kinds=('doughnut','eight','intersection','turn180','flick','s_bend','recover','avoid','slalom','drift_slalom','pace_slalom','j_turn')
    def __init__(self,kind,initial_state,*,side=1,count=3,entry=None,radius=4.86,
                 target_slip=.543,lead=None,power=1.,hand_arc=None,elevation=None):
        if kind not in self.kinds or side not in (-1,1) or type(count)!=int or not 1<=count<=5:
            raise ValueError('unsupported exercise')
        if entry is None:
            entry={'intersection':9.5,'flick':10.,'s_bend':10.,'j_turn':7.,'turn180':7.,'recover':8.,'drift_slalom':15.,'pace_slalom':20.,'slalom':16.,'avoid':14.5}.get(kind,5.)
        if lead is None:
            lead={'intersection':.23,'flick':.56,'s_bend':.22,'turn180':.74}.get(kind,.48)
        if hand_arc is None:hand_arc=.43 if kind in ('intersection','s_bend') else .30
        if not (3.5<=entry<=(20 if kind=="pace_slalom" else 17) and 3<=radius<=9 and .2<=target_slip<=.85
                and .1<=lead<=1 and .45<=power<=1 and .08<=hand_arc<=.7):
            raise ValueError('outside exercise envelope')
        s=initial_state
        heading=complex(s.fx,s.fy)
        if not .94<=abs(heading)<=1.01:
            raise ValueError('invalid initial heading')
        self.initial=self.prev=s
        self.elevation=elevation
        self.origin=complex(s.x,s.y)
        self.heading=heading/abs(heading)
        self.kind,self.side,self.count=kind,side,count
        self.entry,self.radius,self.target_slip=entry,radius,target_slip
        self.lead,self.power,self.hand_arc=lead,power,hand_arc
        self.done=False
        self.failure=None
        self.phase='approach'
        self.turn=self.yaw=self.slip=self.accel=0.
        self.lobe=0
        self.arc0=self.exit_heading=0.
        self.position=0j
        self.stop_since=None
        self.deadline=s.t+10+(count*8 if kind=='doughnut' else count*15 if kind=='eight' else 6)
        if kind=='drift_slalom':self.deadline+=3.
        self.direction=side
        self.exit=None
        self.latency=.08
        self.detected=False
        self.retry=None
        self.carry=0.

    def _give(self,phase,steer=0.,gas=0.,brake=0.,hand=0):
        self.phase=phase
        if hand:
            return clamp(steer,-1,1),0.,0.,1,phase
        if brake>0:
            return clamp(steer,-1,1),0.,clamp(brake),0,phase
        return clamp(steer,-1,1),clamp(gas),0.,0,phase

    def _halt(self,s,reason=None):
        if reason and self.failure is None:
            self.failure=reason
        if s.planar>.16:
            self.stop_since=None
            if s.speed>1.4 and abs(self.slip)<.5:
                return self._give('brake',brake=.94)
        elif self.stop_since is None:
            self.stop_since=s.t
        elif s.t-self.stop_since>=.55:
            self.done=True
        return self._give('hold',hand=1)

    def _measure(self,s):
        old=self.prev
        dt=s.t-old.t
        f=complex(s.fx,s.fy)
        delta=phase(f/complex(old.fx,old.fy))
        self.turn+=delta
        if dt>0:
            self.yaw+=(delta/dt-self.yaw)*(1-exp(-dt/.064))
            self.accel+=((s.planar-old.planar)/dt-self.accel)*(1-exp(-dt/.095))
        self.slip=-phase(complex(s.vx,s.vy)/f) if s.planar>=2 else 0.
        self.position=(complex(s.x,s.y)-self.origin)/self.heading
        self.prev=s

    def _begin(self):
        self.retry=None
        self.arc0=self.turn
        self.direction=self.side*(-1 if self.lobe%2 else 1)
        self.phase='load'

    def _aim(self):
        if self.kind=='doughnut':
            return self.side*(self.count*tau+pi)
        if self.kind=='eight':
            return self.side*(1.5*pi if self.lobe%2==0 else 0.)
        if self.kind=='turn180':
            return self.side*pi
        if self.kind=='s_bend' and self.lobe:
            return 0.
        return self.side*pi/2

    def _track(self,s):
        d=self.direction
        slip=d*self.slip
        rate=d*self.yaw
        # Confine this stop to the powered lobe. After an interrupted
        # slide, full lock can turn into accelerating across the pad.
        # Do not count a stopped attempt as a recovered crossover.
        if self.kind=='eight' and self.phase=='slide' and s.planar>10.5 and abs(self.slip)<.24:
            return self._halt(s,'eight regained grip at speed')
        # One attempt per lobe when full lock no longer generates enough
        # turning rate for the observed speed. Keep the hard stop above.
        if self.kind=='eight' and self.phase=='slide':
            if (self.retry is None and s.planar>=5.7 and 0<rate<1.18
                    and -.25<slip<.52 and d*(self._aim()-self.turn)>1.1):
                self.retry=(self.turn,s.t)
            if self.retry:
                angle,started=self.retry
                if (s.planar>4.8 and rate<1.55 and slip<.62
                        and d*(self.turn-angle)<.43 and s.t-started<.48):
                    return self._give('slide',-d,hand=1)
                self.retry=False
        # If the tires hook up after a neutral interval, applying full
        # power on full lock makes the radius grow across the apron.
        # Restore breakaway before feeding power back in. Never overlap.
        if self.kind=='doughnut' and self.turn*d>1.5 and self.phase=='slide' and s.planar>=5.7:
            if (slip<.24 and rate<1.15) or (slip<.32 and s.planar>9):
                return self._give('slide',-d,hand=1)
        # Match the reference body slide, without estimating wheelspin.
        target=6.81
        deficit=target-s.planar
        steering=1-clamp(.44*(slip-self.target_slip-.10)+.12*(rate-s.planar/self.radius),0,.16)
        throttle=self.power-clamp(-deficit-1.3,0,1)*.18
        if slip>.91 or rate>2.6:
            return self._give('catch',d*.58)
        return self._give('slide',-d*steering,throttle)

    def _crossing(self,s,approach=False):
        heading=0. if self.lobe%2==0 else -self.side*pi/2
        lane=(self.position-2.5)/unit(heading)
        velocity=self.turn-self.slip
        error=remainder(heading-self.turn,tau)
        predicted=error-(.22+self.latency)*self.yaw
        # Aim through a shared gate onto the next tangent. Use the forward
        # projection of the velocity to allow time for delayed steering.
        offset=lane.imag+s.planar*(.15+self.latency)*sin(velocity-heading)
        desired=-atan2(offset,clamp(-lane.real+1,3.,6.))
        correction=clamp(-1.5*(predicted+desired),-.62,.62)
        stick=0 if abs(correction)<.03 else correction+(.16 if correction>0 else -.16)
        if not approach and abs(self.slip)>.24:
            return self._give('cross')
        if self.lobe==2*self.count:
            if lane.real>=3.5 and abs(error)<.18 and abs(self.yaw)<.4:
                self.exit_heading=heading
                self.exit=self.position
                return self._exit(s)
        elif lane.real+self.latency*s.planar>=3.5:
            self._begin()
            return self._give('load',-self.direction)
        if lane.real>9 or lane.real< -22 or abs(lane.imag)>12:
            return self._halt(s,'missed crossing')
        demand=(self.entry-s.planar-.75*self.latency*self.accel)*.45+.04
        return self._give('cross' if not approach else 'approach',stick,demand,clamp(-demand-.18,0,.44))

    def _reverse(self,s):
        # LT is ordinary brake-to-reverse. Reverse lock and castor are
        # inverted relative to forward travel. Read both speed and body yaw
        # before asking the powertrain for forward engagement.
        angle=self.side*self.turn
        rate=self.side*self.yaw
        if self.phase=='approach':
            if s.speed>-.94*self.entry:
                return self._give('approach',brake=1)
            self.phase='back'
        if angle<1.4 and s.speed<-.4:
            return self._give('back',self.side,brake=1)
        if angle+rate*.4<pi:
            return self._give('pivot',-self.side,gas=1.)
        self.exit_heading=self.side*pi
        return self._exit(s)

    def _lane(self,s):
        """Spatial gates use x along the initial straight, y to the left."""
        x,y=self.position.real,self.position.imag
        drift=self.kind=='drift_slalom'
        fast=self.kind=='pace_slalom'
        slalom=drift or fast or self.kind=='slalom'
        end=172 if drift else 158 if slalom else 99
        if drift and (abs(y)>4. or abs(self.slip)>.82):
            return self._halt(s,'sweep envelope')
        if abs(y)>8 or abs(self.turn)>.95:
            return self._halt(s,'lane departure')
        if x>=end:
            return self._halt(s)
        if drift:
            # Aim through the same six virtual gates. A spatial handbrake
            # zone initiates each reversal. Stop feeding lock as yaw or
            # lateral slip builds, then resume the common preview controller.
            k=round((x-30)/22)
            dx=30+22*k-x
            d=self.side*(-1)**k
            if (0<=k<6 and (-2.1 if k==5 else -3.5)<dx<8
                    and -d*self.slip<.22 and -d*self.yaw<1.55):
                if dx>4.5 and s.planar>10:
                    return self._give('kick',.94*d,hand=1)
                return self._give('slide',d*.94,.55)
        if slalom:
            def reference(station):
                if not 10<station<160:return 0.
                return (2.55 if drift else 2.75 if fast else 2.92)*cos(pi*(station-30)/22)*clamp(min(station-10,160-station)/18)
        else:
            # Arm the escape path at the detection line. The stop and
            # hazard vetoes in the host remain authoritative.
            def reference(station):
                r=clamp(min(station-24,93-station)/26)
                return 4.0*r*r*r*(10+r*(-15+6*r))
        speed=s.planar
        # The fast six-gate line needs earlier turn-in and a longer
        # look-ahead in metres as the rack limit falls with speed.
        lead=speed*(self.latency+(.29 if fast else .18))
        preview=clamp(.48*speed,4,11) if fast else clamp(.50*speed,4,10)
        xf=x+lead
        yf=y+lead*sin(self.turn-self.slip)
        delta=complex(preview,self.side*reference(xf+preview)-yf)
        angle=phase(delta)-self.turn-(.18 if fast else .16)*self.yaw
        curvature=2*sin(angle)/abs(delta)
        # Inverse rack and pad response. Closed-loop correction uses
        # measured heading and lateral position across each gate.
        road=atan2(2.70*curvature,1.)
        fraction=clamp(road*(1+.0065*speed*speed)/.675,-1.,1.)
        stick=0. if abs(fraction)<.002 else -(.13+.87*abs(fraction)**.8)*(1 if fraction>0 else -1)
        pace=(18. if drift and x>154 and abs(self.slip)<.1 else self.entry)-speed-.7*self.latency*self.accel
        return self._give(self.kind,stick,clamp(.23+.35*pace),clamp(-.3*(pace+1.5)))

    def _exit(self,s):
        first=self.phase=='slide'
        cmd=self._unwind(s)
        if self.kind!='intersection':
            return cmd
        d=self.side
        if first:
            # Taper the first catch from full eligibility at .28 rad to
            # none at .35. Latch the limit so a later sample cannot rearm it.
            self.carry=clamp((.35-d*self.slip)/.07)
        steer,rt,lt,hand,phase=cmd
        power=catch_power(self.carry,d*steer,d*(self.exit_heading-self.turn),d*self.yaw,d*self.slip)
        if power and phase=='recover' and not (rt or lt or hand):
            return self._give(phase,steer,power)
        self.carry=0.
        return cmd

    def _unwind(self,s):
        # Unwind the rack and hold an intended heading. Keep acceleration
        # available once the lateral velocity and heading are under control.
        delta=remainder(self.exit_heading-self.turn,tau)
        e=delta-.26*self.yaw
        if self.kind in ('intersection','flick','s_bend','recover'):
            # Project current yaw through the measured input lag. Use
            # opposite lock to check rotation before losing forward speed.
            e=delta-(.16+self.latency)*self.yaw
            if abs(self.slip)>.18 or abs(self.yaw)>.8:
                steer=clamp(-1.85*e+.85*self.slip,-1,1)
                return self._give('recover',steer)
        if abs(self.slip)>.25:
            return self._give('recover',clamp(.45*self.slip,-.52,.52) if abs(self.slip)>.85 else 0.)
        if self.exit is None:
            self.exit=self.position
        distance=((self.position-self.exit)/unit(self.exit_heading)).real
        if self.kind=='recover':
            e-=clamp(.15*self.position.imag,-.38,.38)
        if self.kind=='intersection':
            cross=self.side*(self.position.real-18.)
            e+=clamp(.105*cross,-.48,.48)
        if distance>7 and (self.kind!='recover' or abs(self.position.imag)<1.1) and abs(delta)<.19 and abs(self.slip)<.10 and abs(self.yaw)<.24:
            return self._halt(s)
        if distance>17:
            return self._halt(s,'exit')
        steer=clamp(-2*e,-.72,.72)
        return self._give('depart',steer,clamp((10.-s.planar)*.25,0,.8))

    def step(self,s):
        a=self.initial
        if (self.done or (s.epoch,s.car)!=(a.epoch,a.car) or
            not all(isfinite(v) for v in (s.t,s.x,s.y,s.z,s.fx,s.fy,s.vx,s.vy,s.hp,s.speed))
            or not .94<=hypot(s.fx,s.fy)<=1.01 or not 0<=s.t-self.prev.t<=.24):
            if not self.done:self.failure='invalid observation'
            self.done=True
            return self._give('release')
        self._measure(s)
        if self.phase in ('brake','hold') or self.failure:
            return self._halt(s)
        rise=self.elevation(s)-self.elevation(a) if self.elevation else 0.
        if s.hp<a.hp-.01 or s.air or s.planar>22 or not abs(s.z-a.z-rise)<=1.2:
            return self._halt(s,'unsafe')
        if s.t>self.deadline:
            return self._halt(s,'timeout')
        if a.planar<.1 and s.planar>.35 and not self.detected:
            self.detected=True
            self.latency=clamp(s.t-a.t-.05,.01,.30)
        if self.kind in ('slalom','drift_slalom','pace_slalom','avoid'):
            return self._lane(s)
        if self.phase in ('recover','depart'):
            return self._exit(s)
        if self.kind=='j_turn':return self._reverse(s)
        if self.phase=='approach':
            if self.kind=='eight':return self._crossing(s,True)
            if self.kind=='recover':
                self.exit_heading=0.
                return self._exit(s)
            if self.kind=='intersection' and self.position.real<5-s.planar*self.latency:
                return self._give('approach',gas=clamp(.18+.40*(self.entry-s.planar-self.accel*self.latency)))
            if s.planar<self.entry-.75*self.latency*max(0.,self.accel):
                return self._give('approach',gas=1)
            if self.kind=='flick':
                self.phase='feint'
            else:
                self._begin()
        if self.phase=='feint':
            if self.side*self.yaw>-.62 and self.side*self.turn>-.2:
                return self._give('feint',self.side)
            self._begin()
            self.phase='transfer'
        d=self.direction
        arc=d*(self.turn-self.arc0)
        rate=d*self.yaw
        if self.phase=='transfer':
            if rate<-.03 and s.planar>7.8:
                return self._give('transfer',-d,brake=.53)
            self.phase='slide'
        if self.phase=='load':
            if rate<.45 and arc<.08:
                return self._give('load',-d,gas=clamp((5-s.planar)*.4))
            self.phase='kick'
        if self.phase=='kick':
            if arc<self.hand_arc and s.speed>3.4 and d*self.slip<.28:
                return self._give('kick',-d,hand=1)
            self.phase='slide'
        if self.phase=='cross':
            if self.kind=='eight':return self._crossing(s)
            # S-bend. Arrest the first rotation, accelerate through the
            # crossover, then start the mirrored turn once speed recovers.
            error=self.side*pi/2-self.turn
            prediction=error-(.16+self.latency)*self.yaw
            if abs(self.slip)>.18 or abs(self.yaw)>.8:
                return self._give('cross',clamp(-1.85*prediction+.85*self.slip,-1,1))
            if s.planar<self.entry-.75*self.latency*max(0.,self.accel) or abs(error)>.24:
                return self._give('cross',clamp(-2*prediction,-.72,.72),clamp((self.entry+.8-s.planar)*.4))
            self._begin()
            return self._give('load',-self.direction)
        aim=self._aim()
        remaining=d*(aim-self.turn)
        lead=self.lead
        if self.kind=='flick':lead+=clamp((self.latency-.10)*.6,0,.06)
        if remaining>max(.06,rate*lead):
            return self._track(s)
        self.lobe+=1
        if (self.kind=='eight' and self.lobe<=2*self.count) or (self.kind=='s_bend' and self.lobe<2):
            return self._give('cross')
        self.exit_heading=aim
        return self._exit(s)
