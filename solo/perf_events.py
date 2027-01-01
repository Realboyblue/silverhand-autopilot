# SPDX-License-Identifier: MIT
"""Offline, isolated event exercises. No live sensing or actuation.

An obstacle cue comes from the test environment, never the pilot. The
caller owns occupancy and vetoes. These are not public-road policies.
"""
from cmath import phase
from dataclasses import dataclass
from math import atan2, exp, isfinite, pi, sin

from performance import Performance, clamp


@dataclass(frozen=True)
class Hazard:
    seq: int
    ahead: float       # measured metres along the initial straight
    clear_side: int    # externally verified escape corridor, +1 left, -1 right


class SuddenObstacle(Performance):
    """Standing start to a blind, stationary centreline obstruction.

    Until the first sighting there is no target station or preferred side.
    Supply a fresh cue on detection and clear=True while the swept path
    remains available. Missing clearance, changed cues or inadequate space
    latch a stop. A cue isn't a substitute for pedestrian/collision vetoes.
    """
    def __init__(self,initial_state):
        super().__init__('avoid',initial_state)
        self.station=0.
        self.hazard=None

    def step(self,s,*,cue=None,clear=False):
        self.cue=cue
        self.clear=clear
        return super().step(s)

    def _lane(self,s):
        self.station=((complex(s.x,s.y)-complex(self.initial.x,self.initial.y))/self.heading).real
        if self.clear is not True:
            return self._halt(s,'path veto')
        if self.cue is not None:
            c=self.cue
            if (not isinstance(c,Hazard) or c.seq!=s.seq or c.clear_side not in (-1,1)
                    or not isinstance(c.ahead,(int,float)) or not isfinite(c.ahead)):
                return self._halt(s,'invalid cue')
            station=self.station+c.ahead
            if self.hazard is None:
                if not max(30.,2.*s.planar)<=c.ahead<=48. or not 0.<station<=90.:
                    return self._halt(s,'cue outside envelope')
                self.hazard,self.side=station,c.clear_side
                # Align the *path reference* to the sighted obstacle. The
                # existing avoidance path places the obstacle at local x=55.
                offset=station-55.
                self.origin+=offset*self.heading
                self.position-=offset
            elif c.clear_side!=self.side or abs(station-self.hazard)>.75:
                return self._halt(s,'changed obstacle')
        if self.hazard is not None:
            return super()._lane(s)
        if self.station>45. or abs(self.position.imag)>1. or abs(self.turn)>.12:
            return self._halt(s,'approach ended')
        pace=self.entry-s.planar-.7*self.latency*self.accel
        return self._give('scan',gas=.23+.35*pace,brake=-.3*(pace+1.5))


class WideCorner(Performance):
    """Disarmed understeer recovery drill, entering an 18 m bend too fast.

    Compare observed velocity-direction rate to the path's required rate.
    A persistent shortfall under lock triggers a lift, controlled braking
    and a reduction of lock. Reapply power only upon recapture.
    """
    def __init__(self,initial_state,*,side=1,entry=17.):
        super().__init__('avoid',initial_state,side=side,entry=entry)
        self.travel_rate=0.
        self.shortfall=0.
        self.locked_since=None
        self.triggered=False
        self.cross_track=0.

    def _measure(self,s):
        dt=self.elapsed=s.t-self.prev.t
        if dt>0 and self.prev.planar>3. and s.planar>3.:
            delta=phase(complex(s.vx,s.vy)/complex(self.prev.vx,self.prev.vy))
            self.travel_rate+=(self.side*delta/dt-self.travel_rate)*(1-exp(-dt/.10))
        super()._measure(s)

    def _lane(self,s):
        x,y=self.position.real,self.position.imag*self.side
        theta=self.side*self.turn
        radius=18.
        # Start tangent at x=34, centre (34,18), finish along x=52.
        arc=0. if x<34. else min(pi/2,atan2(x-34.,radius-y))
        error=self.cross_track=(y if x<34. else 52.-x if y>=radius else
                                radius-abs(complex(x-34.,y-radius)))
        if abs(error)>8. or theta>2.25 or theta<-.3:
            return self._halt(s,'outside recovery lane')
        if y>27. and abs(theta-pi/2)<.15 and abs(error)<1. and abs(self.slip)<.1:
            return self._halt(s,None if self.triggered else 'no sustained deficit')
        if y>40.:
            return self._halt(s,'missed exit')

        v=s.planar
        demand=v/radius if 34.<x and y<radius else 0.
        if demand>.75 and self.travel_rate<.75*demand and abs(self.slip)<.25:
            self.shortfall+=self.elapsed
        else:
            self.shortfall=0.
        # Allow steering lag and require measured yaw under sustained lock.
        # A delay or a disconnected controller alone must not count.
        if (self.shortfall>.12 and self.locked_since is not None
                and s.t-self.locked_since>.12+self.latency and self.yaw*self.side>.35):
            self.triggered=True
        target=10.5 if self.triggered else self.entry
        pace=target-v-.7*self.latency*self.accel

        preview=v*(self.latency+.18)
        ref=clamp((x+preview-34.)/radius,0.,pi/2) if x<34. else min(pi/2,arc+preview/radius)
        rate=demand if y+preview*sin(theta)<radius else 0.
        lock=atan2(2.70*rate,max(v,1.))*(1+.0065*v*v)/.675
        correction=1.35*(ref-theta-(.18+self.latency)*self.yaw*self.side)-.10*error
        request=clamp(lock+correction,-1.,1.)
        steer=-self.side*(.13+.87*abs(request)**.8)*(1 if request>0 else -1) if abs(request)>.005 else 0.
        if abs(steer)<.6:
            self.locked_since=None
        elif self.locked_since is None:
            self.locked_since=s.t
        if self.triggered and v>target+1.:
            return self._give('unload',clamp(steer,-.68,.68),brake=clamp(-.19*pace,.10,.66))
        return self._give('recapture' if self.triggered else 'bend',steer,.23+.35*pace,-.3*(pace+1.5))
