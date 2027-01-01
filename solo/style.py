"""Trip preferences shape path scoring and actuation within the safety caps."""
from collections import namedtuple
from dataclasses import dataclass, replace
from math import isfinite


# Inclusive minimum, production default and maximum. These are trip-local
# preferences. No actuator limit, geometry tolerance or scoring rule is here.
GENES={
    'steer_preview': (.51,.56,.62),  # s of speed-dependent lookahead
    'steer_response': (1.85,2.,2.15),  # heading correction
    'corner_entry': (.92,1.,1.),  # fraction of the curve speed envelope
    'brake_preview': (.30,.30,.45),  # s of extra approach reserve
    'throttle': (.90,1.,1.),  # positive drive only
    'pass_cost': (.54,.65,.82),  # lateral cost per metre before a pass
    'commitment': (.24,.24,.40),  # cost per metre of target change
    'clearance': (1.1,1.1,1.8),  # preference for extra usable space
    'recovery_delay': (1.1,1.1,1.5),  # s before considering a verified retreat
    'drift_initiation': (.09,.125,.125),  # rad of slip before trimming power
    'drift_recovery': (5.,5.,6.5),  # power reduction per excess radian
}
Genes=namedtuple('Genes',GENES,defaults=[v[1] for v in GENES.values()])


@dataclass(frozen=True)
class Profile:
    cruise: float
    bike: bool
    slide: bool
    cinematic: bool
    genes: Genes=Genes()
    hoon: bool=False

    def with_genes(self,values:dict):
        """Construct an independent trial. Omitted fields use stock defaults."""
        if not isinstance(values,dict):
            raise ValueError('expected a gene dictionary')
        for name,value in values.items():
            if name not in GENES:
                raise ValueError(f'unknown gene {name!r}')
            low,_,high=GENES[name]
            if (isinstance(value,bool) or not isinstance(value,(int,float))
                    or not low<=value<=high or not isfinite(value)):
                raise ValueError(f'invalid value for gene {name}')
        return replace(self,genes=Genes(**values))

    @classmethod
    def parse(cls, speed, bike, slide, cinematic):
        hoon=speed in ('29','37') and (bike,slide,cinematic)==('0','hoon','1')
        if hoon:
            slide='1'
        if speed not in ('22','29','37') or not {bike,slide,cinematic}<={'0','1'}:
            raise ValueError('invalid driving preferences')
        loose=slide=='1' and int(speed)>22 and bike=='0'
        return cls(int(speed),bike=='1',loose,loose and cinematic=='1',hoon=hoon)

    def apply(self, driver):
        driver.profile=self
        if (self.cruise==37 or self.hoon and self.cruise==29) and self.slide and self.cinematic and not self.bike:
            from slide import Slide
            driver.slide=Slide()
        planner=driver.planner
        planner.slide_controller=getattr(driver,'slide',None) if self.hoon else None
        planner.full_send=self.cruise==37
        # No fixed cruise target on an open Full Send straight. Actual
        # support, stopping room and curvature still bound every option.
        planner.open_speed=(float('inf') if planner.full_send else
                            34. if not self.bike and self.cruise==29 else self.cruise)
        if hasattr(driver,'c'):
            driver.c.flat_out=planner.full_send
            driver.c.full_send_car=planner.full_send and not self.bike
            driver.c.sprint=planner.full_send or (not self.bike and self.cruise==29)
        planner.corner_entry=self.genes.corner_entry
        planner.brake_preview=self.genes.brake_preview
        planner.pass_cost=self.genes.pass_cost
        planner.commitment=self.genes.commitment
        planner.clearance=self.genes.clearance
        planner.lateral=(6.6 if self.bike and self.cruise>29 else 5.0 if self.bike else 4.4 if self.cruise<=22 else
                         5.3 if not self.slide else 6.6 if self.cruise>29 else 6.)
        if self.bike:
            # Allow for rider and lean beyond the numeric 1.10 x .46
            # half-extents. Do not shrink other actors or sight margins.
            planner.half,planner.wide=1.35,.62
            planner.max_curvature=.18
        planner.race=self.cruise>22
        if planner.open_speed>self.cruise and hasattr(driver,'road'):
            driver.road.pace_envelope(planner.open_speed)
        return driver

    def throttle(self,demand,slip,yaw,feed,v,left):
        if demand<=0 or v<6:
            return demand
        # Never weaken a stop or add power beyond the selected trajectory.
        # Back off when the tail steps out or yaw exceeds the preview.
        demand*=self.genes.throttle
        reserve=self.genes.drift_initiation if self.slide else .065
        trim=max(0,abs(slip)-reserve)*(self.genes.drift_recovery if self.slide else 5.)
        if self.cinematic:
            trim+=max(0,abs(yaw)-abs(feed*v)-.18)*.8
            if left>28 and abs(slip)<.08 and abs(yaw)<.22:
                return max(0,demand-trim)
        limit=1. if self.cruise>29 else (.83 if self.bike else .95) if self.cruise>22 else .62
        return max(0,min(demand,limit)-trim)
