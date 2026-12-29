"""Seeded road geometry for the production planner and dynamics.

Synthetic metres and radians. These roads do not reproduce specific game
coordinates. Start parked, accelerate normally, retain the original pin
and leave supported runout beyond it. Only the test environment changes.
"""
from cmath import exp
from math import ceil, pi
from pathlib import Path
from random import Random
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from network import Network
from scenarios import Case,start
from scene import Scene


TRAIN=('fast_s','tightening','chicane')
DIAGNOSTIC=('bike_s','drift_entry','hairpin')


def _turns(label,u,rng):
    # Angle integral and nominal radius. At 6 m/s² lateral acceleration
    # a 100 m bend permits ~24 m/s, a 25 m bend ~12. Geometry forces
    # braking and direction changes without supplying synthetic impulses.
    scale=rng.uniform(.83,1.19)
    angle=rng.uniform(.9,1.1)
    if label in ('fast_s','bike_s'):
        a=(.48+.48*u)*angle
        r=(100-72*u)*scale
        return [(a,r),(-a,.94*r)]
    if label=='tightening':
        return [(.60*angle,(83-46*u)*scale),((.67+.42*u)*angle,(43-32*u)*scale)]
    if label=='chicane':
        a=(.32+.35*u)*angle
        r=(64-51*u)*scale
        return [(a,r),(-2*a,r),(a,r)]
    if label=='drift_entry':
        return [((1.15+.76*u)*angle,(49-33*u)*scale)]
    return [(2.4+.5*u,(29-18*u)*scale)]


def _arc(points,turn,radius):
    """Ramp curvature over the first and last few metres of each arc."""
    ramp=min(5.,abs(turn)*radius*.32)
    length=abs(turn)*radius+ramp
    count=ceil(length/1.6)
    step=length/count
    weights=[min(1.,(i+.5)*step/ramp,(count-i-.5)*step/ramp) for i in range(count)]
    total=sum(weights)
    for weight in weights:
        p,f=points[-1]
        rotation=exp(.5j*turn*weight/total)
        points.append((p+step*f*rotation,f*rotation*rotation))


def _strip(index,poses,width):
    # Share the exact polygon boundary at each joint. Separate strips
    # represent the approach, the compound bend and the final straight.
    length=0.
    for (a,_),(b,_) in zip(poses,poses[1:]):
        length+=abs(b-a)
    left=[p+.5j*width*f for p,f in poses]
    right=[p-.5j*width*f for p,f in reversed(poses)]
    return dict(id=index,width=width,flags=17,group=1,
                points=[[p.real,p.imag,0.] for p,f in poses],
                polygon=[(z.real,z.imag) for z in left+right],
                exits=[(index+1,0,False,length,0.)] if index<3 else [],
                incoming=[index-1] if index>1 else [])


def make(seed,label,difficulty):
    """Return a deterministic complete journey, with no score exceptions."""
    if label not in TRAIN+DIAGNOSTIC or type(difficulty) is not int or not 1<=difficulty<=5:
        raise ValueError('expected a bend family and level 1 through 5')
    rng=Random(seed)
    u=(difficulty-1)/4
    direction=exp(1j*rng.uniform(-pi,pi))
    side=rng.choice((-1,1))
    approach=rng.uniform(85,115)
    runout=rng.uniform(45,60)
    width=rng.uniform(3.8,4.8)+4.8*(1-u)**1.5
    bend=[(direction*approach,direction)]
    for angle,radius in _turns(label,u,rng):
        _arc(bend,side*angle,radius)
    p,f=bend[-1]
    pin=p+runout*f
    net=Network([_strip(1,[(-25*direction,direction),bend[0]],width),
                 _strip(2,bend,width),
                 _strip(3,[bend[-1],(pin+28*f,f)],width)])
    if net.audit['linked']!=2:
        raise ValueError('disconnected synthetic bend')
    bike=label=='bike_s'
    origin=direction*1j*rng.uniform(-.45,.45)
    axis=direction*exp(1j*rng.uniform(-.035,.035))
    s=start(origin,0.,axis,pin,0.,bike)
    return Case(seed,label,s,[],Scene(net),bike,'',(1,2,3),'fixture')
