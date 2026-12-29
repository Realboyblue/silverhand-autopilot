"""Seeded scenes. Routes are witnessed by walking directed connections independently
of the planner under test. An invalid draw stays in the ledger.
"""
from dataclasses import dataclass,replace
from cmath import exp
import math
from random import Random
from functools import lru_cache
from bisect import bisect_right

from drive import State,state
from network import Network
from sensors import Body
from scene import Scene


@dataclass
class Case:
    seed: int
    label: str
    start: State
    bodies: list
    scene: Scene
    bike: bool=False
    fault: str=''
    witness: tuple=()
    reachable: str='unknown'


def start(p,z,f,q,height,bike=False):
    return State(0,'1','sim',0,.033,p.real,p.imag,z+.42,0.,0.,0.,f.real,f.imag,
                 0.,100.,0.,0.,-1,1,0,380 if bike else 1800,q.real,q.imag,height)


def fixture(seed,label):
    rng=Random(seed)
    length=rng.uniform(110,190)
    width=rng.uniform(4.6,5.3)
    lanes=[]
    # Same approach on either side of the uncertain downhill hold
    # threshold. Keep the starting pose flat and the pin on the road.
    grade=rng.uniform(.09,.19) if label=='descent' else 0.
    for i in (-1,0,1):
        y=i*width
        pts=[[-30,y,0],[240,y,0]]
        if grade:
            pts=[[-30,y,0],[25,y,0],[45,y,-10*grade],[240,y,-205*grade]]
        if i==1 and label=='oncoming':
            pts.reverse()
        lanes.append(dict(id=i+2,width=width,flags=17,group=1,points=pts,
                          exits=[],incoming=[]))
    net=Network(lanes)
    bike=label in ('bike','descent')
    p=complex(0,rng.uniform(-.5,.5))
    f=exp(1j*rng.uniform(-.025,.025))
    if label=='turnaround':
        f=-f
    pin=complex(length,0)
    z=9 if label=='unreachable' else -(length-35)*grade
    s=start(p,0,f,pin,z,bike)
    distance=rng.uniform(27,52)
    bodies=[]
    def actor(x,y=0,u=0,kind=0,heading=1,release=0):
        h,w=(.28,.28) if kind in (2,3) else (2.35,.99)
        bodies.append(Body(len(bodies)+1,complex(x,y),complex(heading),.42,u,kind,h,w,release))
    if label in ('lead','oncoming','lost','gap','bike'):
        actor(distance,0,rng.uniform(3,8))
    if label=='oncoming':
        actor(length,width,rng.uniform(9,16),heading=-1)
    if label=='gap':
        actor(5,-width,11)
        actor(-15,width,13)
    if label=='queue':
        for d in (0,15,30):
            actor(distance+d)
    if label in ('block','congestion'):
        for i in (-1,0,1):
            actor(distance,i*width,6 if label=='congestion' else 0,release=8)
    if label=='pole':
        actor(distance,rng.uniform(-.7,.7),kind=3)
    if label=='pedestrian':
        actor(distance,-6,1.8,2,1j)
    if label=='pursuit':
        actor(-25,-width,15,1)
        actor(88,width,6,1,-1j,4)
    if label=='median':
        for j in range(55,110,4):
            bodies.append(Body(100+j,complex(j,2.55),1,.42,0,3,2,.22))
        actor(38,0,4)
    return Case(seed,label,s,bodies,Scene(net),bike,'pinloss' if grade else label,(),
                'negative' if label in ('block','unreachable') else 'fixture')


def historical(folder,tag):
    s=state((folder/'logs'/(tag+'.start')).read_text().split())
    return replace(s,t=0.,seq=0)


def region(q):
    # Geographical folds. Neighbouring pins on the same road stay together.
    return math.floor(q.real/1250),math.floor(q.imag/1250)


def fold(q):
    a,b=region(q)
    value=(a*73+b*137+33)%10
    return 'train' if value<6 else 'validation' if value<8 else 'test'


def downstream(net,parts,split):
    """Continue past the pin through ordinary directed edges on the same fold."""
    yield from parts[:-1]
    lane,lo,pin=parts[-1]
    seen={l.id for l,_,_ in parts}
    remaining=1700.   # at most 12 m/s for 140 seconds
    while True:
        choices=[]
        for end,j,b in net.next.get(lane.id,()):
            other=net.lanes[j]
            if (end<pin or j in seen or other.flags&512 or
                    (lane.id,end,j,b) in net.shifts or not same_split(other,split)):
                continue
            # Prefer straight continuations over turning connectors.
            f=lane.at(end)[2]
            g=other.at(min(b+15,other.length))[2]
            choices.append((-(g/f).real,-end,j,b))
        if not choices or remaining<=0:
            yield lane,lo,lane.length
            return
        _,neg,j,b=min(choices)
        end=-neg
        yield lane,lo,end
        remaining-=end-pin
        seen.add(j)
        lane,lo,pin=net.lanes[j],b,b


class TrafficRoute:
    """One shared 3D station axis. Include the small gaps at native links."""
    def __init__(self,parts):
        self.s=[]
        self.p=[]
        self.z=[]
        self.starts=[]
        def append(p,h):
            step=math.hypot(abs(self.p[-1]-p),self.z[-1]-h) if self.p else 0.
            if self.s and step<1e-7:
                return
            self.s.append(self.s[-1]+step if self.s else 0.)
            self.p.append(p)
            self.z.append(h)
        for lane,a,b in parts:
            append(*lane.at(a)[:2])
            self.starts.append(self.s[-1])
            for k,s in enumerate(lane.s):
                if a<s<b:
                    append(lane.p[k],lane.z[k])
            append(*lane.at(b)[:2])
        self.length=self.s[-1]
        # Station every 2 m. Bound lateral acceleration and propagate the
        # required deceleration back from corners and the last supported stop.
        self.caps=[0.]*(math.ceil(self.length/2)+1)
        ahead=self.at(self.length)[2]
        for k in reversed(range(len(self.caps)-1)):
            f=self.at(2*k)[2]
            angle=math.atan2(abs((ahead/f).imag),(ahead/f).real)
            self.caps[k]=min(12.**2,6./max(1e-5,angle),self.caps[k+1]+12.)
            ahead=f

    def point(self,s):
        s=max(0.,min(self.length,s))
        k=min(len(self.s)-2,bisect_right(self.s,s)-1)
        u=(s-self.s[k])/(self.s[k+1]-self.s[k])
        return self.p[k]+u*(self.p[k+1]-self.p[k]),self.z[k]+u*(self.z[k+1]-self.z[k])

    def at(self,s):
        p,h=self.point(s)
        d=self.point(s+1.7)[0]-self.point(s-1.7)[0]
        return p,h,d/abs(d) if d else 1+0j

    def cap(self,s):
        k=min(len(self.caps)-2,int(s/2))
        return math.sqrt(min(self.caps[k],self.caps[k+1]+6*(2*k+2-s)))

    def ahead(self,station,p,z):
        # Local station projection only. Do not follow another deck or a
        # vehicle on the far side of a loop.
        best=4.
        result=None
        start=bisect_right(self.s,station)-1
        for k in range(start,min(len(self.s)-1,bisect_right(self.s,station+45))):
            a=self.p[k]
            d=self.p[k+1]-a
            if abs(d)<1e-6:
                continue
            rel=(p-a)/d
            u=max(0.,min(1.,rel.real))
            distance=abs((rel-u)*d)
            if distance>=best or abs(self.z[k]+u*(self.z[k+1]-self.z[k])-z)>=2:
                continue
            gap=self.s[k]+u*(self.s[k+1]-self.s[k])-station
            if 0<gap<45:
                best=distance
                result=gap,abs(rel.imag)*abs(d),d/abs(d)
        return result


@dataclass
class TrafficCar(Body):
    cruise: float=0.
    following: float=math.inf

    def follow(self,ego,half,wide,bodies):
        self.following=math.inf
        def limit(gap,v):
            # Leave 2 m at rest and aim for another second when moving.
            # Check relative braking distances separately.
            u=max(0.,gap-2.)
            self.following=min(self.following,
                math.sqrt(max(v,0.)**2+7*u),max(0.,v+(u-self.speed)/1.2))
        # Graph traffic is spawned in increasing path station order. The
        # next car has yet to advance this tick. No future poses are read.
        for b in bodies:
            if b.path is self.path and b.station>self.station:
                limit(b.station-self.station-b.half-self.half,b.speed)
        p=complex(ego.x,ego.y)
        if abs(p-self.p)>46:
            return
        ahead=self.path.ahead(self.station,p,ego.z-.42)
        if ahead:
            distance,side,f=ahead
            shape=complex(ego.fx,ego.fy)/f
            c,s=abs(shape.real),abs(shape.imag)
            if side<self.wide+wide*c+half*s+.15:
                limit(distance-self.half-half*c-wide*s,(complex(ego.vx,ego.vy)/f).real)

    def advance(self,t,dt):
        target=min(self.cruise,self.path.cap(self.station),self.following,
                   math.sqrt(6*max(0.,self.path.length-self.half-self.station)))
        # Hold at rest instead of endlessly creeping through the last cm.
        if target<(.05 if self.speed else .14):
            target=0.
        speed=max(self.speed-6*dt,min(self.speed+2*dt,target))
        self.station=min(self.path.length,self.station+.5*(speed+self.speed)*dt)
        old=self.p
        self.p,h,self.f=self.path.at(self.station)
        self.z=h+.42
        self.speed=speed
        self.velocity=(self.p-old)/dt


def same_split(lane,split):
    return all(fold(q)==split for q in lane.p) and all(
        fold(lane.at(s)[0])==split for s in range(10,int(lane.length),10))


@lru_cache(6)
def sources(net,split):
    return sorted(i for i,l in net.lanes.items() if l.length>52 and not l.flags&(512|32)
                  and fold(l.p[0])==split and same_split(l,split))


def random_trip(net,scene,seed,split,traffic=True):
    rng=Random(seed)
    # Select a pin along a legal forward walk. Do not consult select(),
    # curvature feasibility, estimated performance or sensor predictions.
    for _ in range(40):
        lane=net.lanes[rng.choice(sources(net,split))]
        a=rng.uniform(6,lane.length-28)
        origin=lane
        p,h,f=lane.at(a)
        target=rng.uniform(210,740)
        path=[]
        cur=a
        while len(path)<50:
            edges=[(end,j,b) for end,j,b in net.next.get(lane.id,())
                   if end>=cur and (lane.id,end,j,b) not in net.shifts
                   and not net.lanes[j].flags&512 and
                   same_split(net.lanes[j],split)]
            if cur+target<=lane.length-5 and not lane.flags&32:
                path.append((lane,cur,cur+target))
                break
            if not edges:
                path=[]
                break
            end,j,b=rng.choice(edges)
            if (j,b) in [(l.id,x) for l,x,_ in path]:
                path=[]
                break
            path.append((lane,cur,end))
            target=max(14,target-(end-cur))
            lane,cur=net.lanes[j],b
        else:
            continue
        if path and len(path)>=2:
            q,z,g=lane.at(path[-1][-1])
            if abs(q-p)>100:
                break
    else:
        raise ValueError('no independent witness')
    s=start(p+1j*f*rng.uniform(-.45,.45),h,f*exp(1j*rng.uniform(-.025,.025)),q,z)
    bodies=[]
    route=None
    for idx,(lane,lo,hi) in enumerate(path):
        if not traffic or hi-lo<55 or rng.random()>.57:
            continue
        station=rng.uniform(lo+30,hi-20)
        pt,ground,d=lane.at(station)
        if abs(pt-p)<26:
            continue
        if route is None:
            route=TrafficRoute(downstream(net,path,split))
        speed=rng.uniform(4,12)
        bodies.append(TrafficCar(len(bodies)+1,pt,d,ground+.42,speed,path=route,
                                 station=route.starts[idx]+station-lo,cruise=speed))
    return Case(seed,'traffic' if traffic else 'native',s,bodies,scene,False,'',
                tuple(l.id for l,_,_ in path),'graph')
