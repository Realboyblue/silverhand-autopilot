"""One explicit arm per trial. Record requested and measured values separately."""
from dataclasses import dataclass
import math
from transport import read_frame, FRAME

@dataclass
class State:
    seq: int
    epoch: str
    car: str
    t: float
    dt: float
    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    fx: float
    fy: float
    fz: float
    hp: float
    gas: float
    brake: float
    gear: float
    centered: float
    air: float
    mass: float
    gx: float
    gy: float
    gz: float
    assist: int = 0  # Active frame only. No extra grip or deceleration is guaranteed.

    @property
    def speed(self):
        return self.vx*self.fx+self.vy*self.fy+self.vz*self.fz

    @property
    def planar(self):
        return math.hypot(self.vx,self.vy)


def state(a):
    return State(int(a[0]),a[1],a[2],*map(float,a[3:-1]))


class Stop:
    def __init__(self):
        self.held = None

    def step(self, s):
        if self.held is None and s.speed > 3.6:
            return 0,.72,0
        if s.planar > .14:
            self.held = None
        elif self.held is None:
            self.held = s.t
        return 0,0,1

    def settled(self, s):
        return self.held is not None and s.t-self.held >= .55


def identity(s):
    return s.epoch,s.car,s.gx,s.gy,s.gz
