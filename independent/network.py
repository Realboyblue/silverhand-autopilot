"""Directed, station-aware strategic routes. Connectivity grants no clearance."""
from bisect import bisect_right
from cmath import phase
from collections import Counter, defaultdict
from dataclasses import dataclass
from heapq import heappush, heappop
import json
import math


@dataclass(frozen=True)
class Match:
    lane: int
    station: float
    distance: float
    dz: float
    angle: float


class Lane:
    def __init__(self, record):
        self.id = record['id']
        self.access_only = record["flags"] == (1 | 16 | 128)
        self.polygon = record.get('polygon')
        self.group = record['group']
        self.width, self.flags = record['width'], record['flags']
        self.exits, self.incoming = record['exits'], record['incoming']
        self.p, self.z, self.s = [], [], []
        length = 0.
        for x, y, z in record['points']:
            p = complex(x, y)
            if self.p:
                d = math.hypot(abs(p-self.p[-1]), z-self.z[-1])
                if d < .00001:
                    continue
                if abs(p-self.p[-1]) < .00001:
                    raise ValueError('vertical lane')
                length += d
            self.p.append(p)
            self.z.append(z)
            self.s.append(length)
        if len(self.p) < 2:
            raise ValueError('empty lane')
        self.length = length

    def at(self, station):
        j = max(0, min(len(self.s)-2, bisect_right(self.s, station)-1))
        u = (station-self.s[j])/(self.s[j+1]-self.s[j])
        d = self.p[j+1]-self.p[j]
        return self.p[j]+d*u, self.z[j]+u*(self.z[j+1]-self.z[j]), d/abs(d)


class Network:
    @classmethod
    def load(cls, filename):
        with open(filename) as f:
            data = json.load(f)
        return cls(data['lanes'])

    def __init__(self, records):
        self.lanes = {r['id']: Lane(r) for r in records}
        self.grid = defaultdict(list)
        self.next = defaultdict(list)
        self.prev = defaultdict(list)
        self.audit = Counter()
        self.shifts = {}
        for i, lane in self.lanes.items():
            for j, (p, q) in enumerate(zip(lane.p, lane.p[1:])):
                for cell in self.cells(p, q):
                    self.grid[cell].append((i, j))
            for k, _, sharp, end, start in lane.exits:
                if k not in self.lanes:
                    continue
                target = self.lanes[k]
                if (i not in target.incoming or sharp or not -.01 <= end <= lane.length+.01
                        or not -.01 <= start <= target.length+.01):
                    self.audit['invalid'] += 1
                    continue
                end = min(lane.length, max(0., end))
                start = min(target.length, max(0., start))
                a, h, f = lane.at(end)
                b, z, g = target.at(start)
                if abs(z-h) > .45:
                    self.audit['deck'] += 1
                elif abs(a-b) > .75:
                    self.audit['gap'] += 1
                elif abs(phase(g/f)) > .65:
                    self.audit['heading'] += 1
                else:
                    self.audit['linked'] += 1
                    self.next[i].append((end, k, start))
                    self.prev[k].append((start, i, end))

    def add_changes(self):
        """Propose parallel transfers for rolling evaluation, never a native edge."""
        if self.shifts:
            return
        groups = defaultdict(list)
        for lane in self.lanes.values():
            if not lane.access_only and lane.group and lane.group != 65535 and not lane.flags & 32 and lane.length >= 64:
                groups[lane.group].append(lane)
        for group in groups.values():
            for a in group:
                for b in group:
                    if a is b or abs(a.length-b.length) > .08*a.length:
                        continue
                    for start in range(8, int(a.length)-55, 48):
                        points = []
                        for j in range(0, 49, 2):
                            t = j/48
                            p, z, f = a.at(start+j)
                            station = (start+j)*b.length/a.length
                            q, h, g = b.at(station)
                            delta = (q-p)/f
                            if (abs(z-h) > .45 or abs(phase(f/g)) > .12
                                    or abs(delta.real) > 1.5 or not 3 < abs(delta.imag) < 5.6):
                                break
                            u = t**3*(10+t*(6*t-15))
                            points.append((p+u*(q-p), z+u*(h-z), a.id if t < .5 else b.id))
                        else:
                            self.shifts[a.id,start,b.id,station] = points
                            self.next[a.id].append((start,b.id,station))
                            self.prev[b.id].append((station,a.id,start))

    @staticmethod
    def cells(p, q):
        for x in range(math.floor(min(p.real,q.real)/32), math.floor(max(p.real,q.real)/32)+1):
            for y in range(math.floor(min(p.imag,q.imag)/32), math.floor(max(p.imag,q.imag)/32)+1):
                yield x, y

    def matches(self, p, z, radius, dz, heading=None):
        best = {}
        for c in self.cells(p-radius*(1+1j), p+radius*(1+1j)):
            for i, j in self.grid.get(c, ()):
                lane = self.lanes[i]
                a = lane.p[j]
                d = lane.p[j+1]-a
                u = min(1., max(0., ((p-a)/d).real))
                height = lane.z[j]+u*(lane.z[j+1]-lane.z[j])
                distance = abs(p-a-u*d)
                angle = abs(phase(heading/d)) if heading else 0.
                if distance > radius or abs(height-z) > dz or angle > .62:
                    continue
                s = lane.s[j]+u*(lane.s[j+1]-lane.s[j])
                m = Match(i, s, distance, height-z, angle)
                score = distance**2 + (height-z)**2 + (4*angle)**2
                if i not in best or score < best[i][0]:
                    best[i] = score, m
        return [m for _, m in sorted(best.values(), key=lambda v:v[0])]

    def search(self, origin, targets, blocked=(), limit=5000, *, frontier=False, deviate=()):
        """Dijkstra over (lane, entry). Retry one terminal with a different path."""
        root = origin.lane, origin.station
        # On a retry only, keep the exact rejected prefix out of the
        # ordinary frontier. A viable branch may rejoin at the very same
        # (lane, entry), even several junctions before the destination.
        # This adds at most one state per part of the rejected route.
        if deviate:
            if deviate[0][:2] != root:
                raise ValueError('different departure on route retry')
            lane, _, stop = deviate[-1]
            if len(targets) != 1 or (lane, stop) != (targets[0].lane, targets[0].station):
                raise ValueError('different terminal on route retry')
            root = (*root, 0)
        queue = [(0., root)]
        cost, parent = {root: 0.}, {}
        goals = {m.lane:m for m in targets}
        choices = []
        labels = defaultdict(list)
        while queue:
            d, node = heappop(queue)
            if d > limit:
                break
            prefix = len(node) == 3
            i, entry = node[:2] if prefix else node
            if d != cost[node] or i in blocked:
                continue
            # A path entering upstream for no more than the rolling
            # cost to this station dominates every outgoing continuation.
            # Preserve later cheap entries and early entries before a fork.
            if frontier and not prefix:
                prior = labels[i]
                if any(a <= entry and offset <= d-entry+1e-8 for a,offset in prior):
                    continue
                prior.append((entry,d-entry))
            goal = goals.get(i)
            if goal and goal.station >= entry and not prefix:
                length = d + goal.station-entry
                if length <= limit:
                    choices.append((goal.distance, abs(goal.dz), length, node, goal.station))
                    # For a single retry target the remaining labels cannot
                    # improve the result once their cost exceeds this one.
                    if deviate:
                        limit = length
            # An untrafficked spur can be a departure or terminal.
            # Do not use it as a shortcut or a hypothetical transfer.
            if i != root[0] and self.lanes[i].access_only:
                continue
            for end, k, start in self.next[i]:
                if self.lanes[k].access_only and k not in goals:
                    continue
                if end < entry:
                    continue
                # A transfer consumes 48 m plus a lane-change penalty.
                new = d + end-entry + (78 if (i,end,k,start) in self.shifts else 0)
                if self.lanes[k].flags & 512:
                    new += 12  # Prefer an equally direct traffic connection.
                target = k, start
                if prefix:
                    j = node[2]
                    if (j+1 < len(deviate) and end == deviate[j][2]
                            and target == deviate[j+1][:2]):
                        target = k, start, j+1
                if new < cost.get(target, math.inf):
                    cost[target] = new
                    parent[target] = node, end
                    heappush(queue, (new, target))
        for distance, height, length, node, end in sorted(choices):
            parts = []
            while True:
                parts.append((node[0], node[1], end))
                if node == root:
                    break
                node, end = parent[node]
            yield distance, height, length, parts[::-1]
            if deviate:
                return

    def geometry(self, parts):
        previous = None
        for i, a, b in parts:
            if previous:
                yield from self.shifts.get((*previous, i, a), ())
            previous = i, b
            lane = self.lanes[i]
            for t in [a] + [v for v in lane.s if a < v < b] + [b]:
                p, z, _ = lane.at(t)
                yield p, z, i

    def routes(self, s, limit=5000, blocked=()):
        heading = complex(s.fx, s.fy)
        if abs(heading) < .85 or not any((s.gx,s.gy,s.gz)):
            raise ValueError('missing pose or pin')
        starts = self.matches(complex(s.x,s.y), s.z-.42, 4, 1.25, heading)
        if not starts:
            raise ValueError('no heading and deck match')
        # Do not teleport into a faster parallel lane to improve reachability.
        goals = self.matches(complex(s.gx,s.gy), s.gz, 10, 1.5)
        if not goals:
            raise ValueError('no approach on pin level')
        return self.search(starts[0], goals, blocked, limit)

    def splits(self, parts):
        """Where does the adjacent traffic lane lose the selected exit?"""
        for (source,entry,end),(turn,_,_),(target,_,_) in zip(parts,parts[1:],parts[2:]):
            lane,arm,dest = (self.lanes[i] for i in (source,turn,target))
            if (lane.flags & 32 or not arm.flags & 32 or dest.flags & 32
                    or lane.group in (0,65535) or dest.group in (0,65535)
                    or end-entry<8):
                continue
            p,z,f = lane.at(end-8)
            for m in self.matches(p,z,6,.45,f):
                other = self.lanes[m.lane]
                if other.group!=lane.group or other.flags & 32 or m.angle>.15:
                    continue
                delta = (other.at(m.station)[0]-p)/f
                if not 3<abs(delta.imag)<5.6 or abs(delta.real)>1:
                    continue
                # Only classify a sibling with known, overlapping exits.
                # An unknown successor is not proof of a lane restriction.
                arms = [(k,a) for b,k,a in self.next[other.id]
                        if 0<=b-m.station<=16 and self.lanes[k].flags & 32]
                outlets = [{i for b,i,_ in self.next[k] if b>=a} for k,a in arms]
                if not outlets or not all(outlets):
                    continue
                exits = [self.lanes[i] for i in set.union(*outlets)]
                if all(not x.flags & 32 and x.group not in (0,65535,dest.group)
                       for x in exits):
                    yield turn, 1 if delta.imag>0 else -1


def reference(geometry, pin, speed, junctions=(), splits=()):
    """Use only network stations. GPS vertex transforms do not apply here."""
    from path import Path
    points, deck, ids = zip(*geometry)
    road = Path(points, speed, network=True)
    road.deck, road.ids = [deck[0]], [ids[0]]
    total = 0.
    a, h = points[0], deck[0]
    for p, z, i in zip(points[1:], deck[1:], ids[1:]):
        d = abs(p-a)
        if d < .1:
            continue
        while len(road.deck) <= total+d:
            road.deck.append(h + (z-h)*(len(road.deck)-total)/d)
            road.ids.append(i)
        total += d
        a, h = p, z
    if len(road.deck) != road.end+1 or max(map(abs,road.k)) > .129:
        raise ValueError('infeasible network reference')
    road.goal = pin
    # Distance to a directed junction that turns or splits. Calculate
    # before arming so tactical choices do not search the whole network.
    road.junction = [math.inf]*len(road.ids)
    road.split = {}
    for turn, side in splits:
        road.split.setdefault(side,set()).add(turn)
    for side, turns in road.split.items():
        distance = math.inf
        remaining = [distance]*len(road.ids)
        for j in range(road.end,-1,-1):
            distance = 0 if road.ids[j] in turns else distance+1
            remaining[j] = distance
        road.split[side] = remaining
    distance = math.inf
    for j in range(road.end,-1,-1):
        distance = 0 if road.ids[j] in junctions else distance+1
        road.junction[j] = distance
    return road


def choose(net, s, speed, limit, blocked=()):
    pin = complex(s.gx,s.gy)
    options = list(net.routes(s, limit, blocked))
    # A short GPS-only turn can displace an executable traffic route to
    # the same goal in Dijkstra's best-cost table. Retain both proposals.
    if any(net.lanes[i].flags & 512 for *_, parts in options for i,_,_ in parts):
        excluded = set(blocked) | {i for i,lane in net.lanes.items() if lane.flags & 512}
        options.extend(net.routes(s,limit,excluded))
    # Prefer an in-gate approach, then minimize travel cost among nearly
    # coincident projections. Leave the physical arrival tests unchanged.
    options.sort(key=lambda o: (o[0] > 4, round(o[0],1), o[2]))
    for miss, dz, cost, parts in options:
        geometry = list(net.geometry(parts))
        try:
            junctions = sorted({i for i,_,_ in parts if net.lanes[i].flags & 32})
            splits = sorted(set(net.splits(parts)))
            road = reference(geometry, pin, speed, junctions, splits)
            road.project(complex(s.x,s.y), complex(s.fx,s.fy), 0)
        except ValueError:
            continue
        connectors = sorted({i for i,_,_ in parts if net.lanes[i].flags & 512})
        return road, dict(parts=parts, junctions=junctions, splits=splits, connectors=connectors, pin=[s.gx,s.gy,s.gz], cost=cost, miss=miss,
                          geometry=[[p.real,p.imag,z,i] for p,z,i in geometry])
    raise ValueError('no connected feasible reference within budget')


def restore(filename, speed):
    with open(filename) as f:
        data = json.load(f)
    road=reference([(complex(x,y),z,i) for x,y,z,i in data['geometry']],
                   complex(*data['pin'][:2]),speed,data.get('junctions',()),data.get('splits',()))
    road.stop_bound=data.get('stop_bound')
    road.kerb_bound=data.get('kerb_bound')
    return road
