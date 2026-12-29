"""Seeded closed-loop manoeuvres. All positions and speeds use metres and seconds."""
from cmath import exp
from math import pi
from random import Random

from network import Lane, Network
from scenarios import Case, TrafficCar, TrafficRoute, start
from scene import Scene
from sensors import Body

TRAIN = ('moving_queue', 'stopped_queue', 'moving_gap', 'cut_in',
         'consecutive_pass', 'oncoming', 'obstruction')
DIAGNOSTIC = ('closing_police', 'bike_split', 'turnaround')


class QueueCar(TrafficCar):
    """Stay stopped until the queue discharges, then accelerate as normal."""
    def advance(self, t, dt):
        if t >= self.release:
            super().advance(t, dt)


def make(seed: int, label: str, difficulty: int) -> Case:
    """Build an unfiltered encounter without consulting the policy or simulator."""
    if label not in TRAIN + DIAGNOSTIC:
        raise ValueError('unknown manoeuvre')
    if type(difficulty) is not int or not 1 <= difficulty <= 5:
        raise ValueError('difficulty must be an integer from one to five')
    rng = Random(seed)
    level = difficulty - 1
    bike = label == 'bike_split'
    police = label == 'closing_police'
    length = rng.uniform(205, 250) + 17*level
    width = rng.uniform(4.8, 5.15) - .1*level
    if bike:
        width = rng.uniform(3.76, 3.97) - .09*level
    if label == 'consecutive_pass':
        length += 105
    origin = complex(rng.uniform(-500, 500), rng.uniform(-500, 500))
    forward = exp(1j*rng.uniform(-pi, pi))
    side = rng.choice((-1, 1))

    def point(x, y=0.):
        return origin + forward*complex(x, y)

    def lane(index, points):
        return dict(id=index+2, width=width, flags=17, group=1, exits=[], incoming=[],
                    points=[(p.real,p.imag,0.) for p in points])

    # Keep traffic on its deck for the complete 140 s trial, even if the
    # driver stalls. Only the opposing lane runs back towards the origin.
    road, routes = [], {}
    left = -1800 if label == 'oncoming' else -100
    right = 3800 if police else 2100
    for i in ((0,1) if bike else (-1,0,1)):
        ends = [point(left,i*width), point(right,i*width)]
        if i == 1 and label == 'oncoming':
            ends.reverse()
        road.append(lane(i, ends))
    net = Network(road)
    heading = forward*exp(1j*rng.uniform(-.025,.025))
    if label == 'turnaround':
        heading = -heading
    state = start(point(0,rng.uniform(-.3,.3)),0,heading,point(length),0,bike)
    bodies = []

    def car(x, i, cruise, release=0., merge=False):
        # Vehicles in a queue share the station axis used by graph traffic.
        # A merging car owns a smooth independent trajectory into a clear lane.
        if i not in routes:
            line = net.lanes[i+2]
            if merge:
                begin = x + rng.uniform(8,14)
                span = rng.uniform(35,40) - level
                pts = [point(left,i*width)]
                for k in range(21):
                    u = k/20
                    blend = u**3*(10+u*(6*u-15))
                    pts.append(point(begin+u*span,i*width*(1-blend)))
                pts.append(point(right))
                line = Lane(lane(i,pts))
            routes[i] = TrafficRoute([(line,0.,line.length)])
        path = routes[i]
        station = abs(point(x,i*width) - path.p[0])
        p,z,f = path.at(station)
        speed = 0. if release else cruise
        bodies.append(QueueCar(len(bodies)+1,p,f,z+.42,speed,release=release,
                               path=path,station=station,cruise=cruise,velocity=f*speed))

    def fixed(x, y, half, wide):
        bodies.append(Body(len(bodies)+1,point(x,y),forward,.42,kind=3,half=half,wide=wide))

    distance = rng.uniform(42,54) - 3*level
    slow = rng.uniform(4.3,6.1)
    count = 2 + level//2
    if label in ('moving_queue', 'stopped_queue'):
        stopped = label == 'stopped_queue'
        spacing = rng.uniform(8,10) if stopped else rng.uniform(14,17)
        for j in range(count):
            release = 9+2*level+(count-j-1)*1.1 if stopped else 0.
            car(distance+j*spacing,0,8. if stopped else slow,release)
        if level >= 2:
            car(-13,side,11.)
    elif label == 'moving_gap':
        car(distance,0,slow)
        spacing = rng.uniform(40,46) - 3*level
        gap = rng.uniform(-9,4)
        for x in (gap-spacing/2,gap+spacing/2):
            car(x,side,11.)
        car(-18+level*2,-side,10.)
    elif label == 'cut_in':
        car(distance-8,side,rng.uniform(7,9),merge=True)
        car(-12+2*level,-side,11.)
    elif label == 'consecutive_pass':
        spacing = rng.uniform(48,58) - 3*level
        for j in range(2+int(level>=3)):
            car(distance+j*spacing,0,slow)
    elif label == 'oncoming':
        car(distance,0,slow)
        for j in range(1+level//2):
            car(rng.uniform(115,135)+j*57,1,11.5)
    elif label == 'closing_police':
        car(distance+15,0,slow)
        speed = 17+level
        bodies.append(Body(2,point(-35+3*level,side*width),forward,.42,speed,
                           kind=1,velocity=speed*forward))
    elif bike:
        for i in (0,1):
            for j in range(count):
                car(distance+15*j+rng.uniform(-2,2),i,slow)
    elif label == 'obstruction':
        fixed(distance,rng.uniform(-.5,.5),1.8,.95)
        fixed(distance+62,side*width,.32,.32)
        if level >= 2:
            fixed(distance+110,-side*.6,1.6,.92)
    else:
        # Empty turnaround space at the start, parked traffic beyond it.
        car(distance+24,side,0.)
        car(distance+42,-side,0.)
    return Case(seed,label,state,bodies,Scene(net),bike,'pursuit' if police else '',
                (2,),'fixture')
