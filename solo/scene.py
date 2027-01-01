"""Offline surface queries in game metres. Never reads the live observer.

The lane resource is a prior for the road surface, not a collision mesh.
A missing observation is encoded as -999, a steep face as -998, and a
measured bumper-height hit as -997, as in independent/observer.lua.
"""
from dataclasses import dataclass
from math import floor, isfinite
from pathlib import Path

_MISSING = (-999., 0.)
_TILE = 8


@dataclass(frozen=True)
class LaneTraits:
    """Opaque native traffic fields. None denotes an omitted material."""
    speed_code: int
    lane_number: int | None
    materials: tuple


class RecordedStrips:
    """Local terrain observations, indexed by position on one saved route.

    Keep direct observations local. Interpolate between agreeing lateral
    samples only over supported lane geometry. In particular -997 is
    evidence of a wall along a directional ray, not a surveyed post centre.
    Load only the selected split and never use these to score the same data
    as independent geometry predictions.
    """
    def __init__(self, road, lines, traversed=()):
        self.cells = {}
        self.dropouts = []
        cross_sections = {}
        sections = {}
        repeats = {}
        token = None
        for line in lines:
            row = line.split()
            if not row:
                continue
            if len(row)<25 or (len(row)-5)%20 or row[2]!=row[-1]:
                raise ValueError('incomplete road batch')
            if token is None:
                token = row[2]
            if token!=row[2]:
                raise ValueError('route changed within capture')
            for j in range(3,len(row)-2,20):
                tag = int(row[j])
                if tag in sections and tag not in repeats:
                    continue
                layer,station = divmod(-tag-1,30000) if tag<0 else (-1,tag)
                if 22000<=station<=22016:
                    if layer>2:
                        continue
                elif station>road.end or station>=22000 or layer>6:
                    continue
                values = list(map(float,row[j+1:j+20]))
                if not all(map(isfinite,values)):
                    raise ValueError('nonfinite observation')
                cells = list(zip(values[1::2],values[2::2]))
                if tag not in sections:
                    sections[tag] = layer,station,cells
                    if cells[4][0]==-999:
                        repeats[tag] = {}
                elif len(repeats[tag])<2:
                    if cells[4][0]==-999:
                        repeats[tag].clear()
                    else:
                        repeats[tag].setdefault(values[0],cells)
        for tag,(layer,station,cells) in sections.items():
            offset = (.8,.4,1.2,.2,.6,1.,1.4,0.)[layer]
            p,f,z = self._pose(road,station)
            origin = p+1j*f*offset
            later = list(repeats.get(tag,{}).values())
            if later:
                # An empty first scan is still presented to the driver.
                # Reconstruct only corroborated ground underneath it.
                crossed = (len(later)==1 and abs(later[0][4][0]-z)<.16 and
                           any(abs(q-origin)<.4 and abs(h-later[0][4][0])<.12
                               for q,h in traversed))
                if len(later)==2 or crossed:
                    missing=tuple(i for i,(h,_) in enumerate(cells) if h==-999)
                    self.dropouts.append((tag,origin,f,z,missing))
                    # A failed centre ray can coexist with a real wall on
                    # the shoulder. Never replace those measured cells.
                    cells=[self.confirm(a,b,z) if original[0]==-999 else original
                           for original,a,b in zip(cells,later[0],later[-1])]
            for k,(h,m) in enumerate(cells):
                side = offset+1.6*(k-4)
                cross_sections.setdefault(station, []).append((side,h,m))
                point = p+1j*f*side
                if h>-900 and abs(h-z)>1.5:
                    continue
                key = floor(point.real),floor(point.imag)
                self.cells.setdefault(key,[]).append((point,f,z,h,m))
        # Coarse strips at 1.6 m pitch and finer strips at .8, .4 or
        # .2 m can coexist. A native deck elevation between two aligned
        # ground hits can otherwise create an artificial pair of kerbs.
        self.brackets = {}
        for station,section in cross_sections.items():
            p,f,z = self._pose(road,station)
            section.sort()
            for (a,h,m),(b,k,n) in zip(section,section[1:]):
                if (b-a<=.34 or b-a>1.60001 or min(h,k)<-900
                        or max(abs(h-z),abs(k-z))>.45 or max(abs(m),abs(n))>.16
                        or abs(n-m)>.04 or abs(k-h-(m+n)*.5*(b-a))>.045):
                    continue
                u,v = p+1j*f*a,p+1j*f*b
                segment = u,f,b-a,h,k,m,n
                for x in range(floor(min(u.real,v.real)-.34),floor(max(u.real,v.real)+.34)+1):
                    for y in range(floor(min(u.imag,v.imag)-.34),floor(max(u.imag,v.imag)+.34)+1):
                        self.brackets.setdefault((x,y),[]).append(segment)

    @staticmethod
    def _pose(road,station):
        if station<22000:
            return road.p[station],road.f[station],road.deck[station]
        # terminal.strips extends the final tangent from -8 through +8.
        # Grade is for deck association only. The ray supplies ground.
        x = station-22008
        n = min(6,road.end)
        grade = (road.deck[-1]-road.deck[-1-n])/n if n else 0.
        f = road.f[-1]
        return road.p[-1]+x*f,f,road.deck[-1]+x*grade

    def refine(self, p, f, z, tolerance, native):
        """Correct native height only. Never extend support over an edge."""
        if native[0]<-900:
            return native
        closest = .34
        result = native
        for start,axis,width,h,k,m,n in self.brackets.get((floor(p.real),floor(p.imag)),()):
            local = (p-start)/axis
            if abs(local.real)>closest or not 0<local.imag<width:
                continue
            u = local.imag/width
            height = h+u*(k-h)
            if abs(height-z)<=tolerance and abs(height-native[0])<=.45:
                result = height,(m+u*(n-m))*(f/axis).real
                closest = abs(local.real)
        return result

    @staticmethod
    def confirm(first,second,z):
        a,b=first
        h,m=second
        for hit in (-997,-998):
            if hit in (a,h):
                return hit,0.
        if abs(a-z)>1.5 or abs(a-h)>.06 or abs(b-m)>.04:
            return _MISSING
        return second

    def first_miss(self,p,f,z,seen):
        for tag,origin,axis,h,missing in self.dropouts:
            if tag not in seen and abs(p-origin)<=.34 and abs(f-axis)<.08 and abs(z-h)<1.5:
                seen.add(tag)
                return missing
        return ()

    @classmethod
    def from_capture(cls, stem):
        from network import restore
        stem = Path(stem)
        if any(stem.parent.glob(stem.name+'.swap*')):
            raise ValueError('split replacement routes before overlay')
        road = restore(str(stem)+'.route',37)
        import json
        data=json.loads(Path(str(stem)+'.route').read_text())
        version=data.get('corner_line',0)
        if version==1:
            from routes import corner_line
            corner_line(road,37,data.get('alignment'))
            if data.get("conform"):
                from routes import conform
                geometry=[(complex(x,y),z,lane) for x,y,z,lane in data["geometry"]]
                if data["conform"]!=1 or not conform(road,37,geometry):
                    raise ValueError("unsupported lane fit")
        elif version:
            raise ValueError('unknown recorded line version')
        with open(str(stem)+'.road') as records:
            return cls(road,records)

    def sample(self, p, f, z, tolerance, strip):
        nearest = .34
        observation = None
        for x in range(floor(p.real-.34),floor(p.real+.34)+1):
            for y in range(floor(p.imag-.34),floor(p.imag+.34)+1):
                for q,tangent,deck,height,slope in self.cells.get((x,y),()):
                    d = abs(q-p)
                    if d>nearest or abs(z-deck)>min(1.5,tolerance):
                        continue
                    cos = (f/tangent).real
                    if height==-997 and (not strip or cos<.98):
                        continue
                    if height>-900 and abs(height-z)>tolerance:
                        continue
                    nearest = d
                    observation = (height,slope*cos)
        return observation


def _triangles(lane, i):
    """Each native side has one vertex per centre station, right in reverse."""
    p, q = lane.p[i:i+2]
    outline = getattr(lane, 'polygon', None)
    if outline and len(outline) == 2*len(lane.p):
        a, b, c, d = (complex(*outline[k]) for k in (i, i+1, -i-2, -i-1))
    else:
        # Synthetic fixtures and older exports only have centre and width.
        h = (q-p)*(.5j*lane.width/abs(q-p))
        a, b, c, d = p+h, q+h, q-h, p-h
        # Rectangles leave an open wedge at the outside of every
        # curved polyline joint. Use shared cross-sections for gentle
        # turns within the same lane. Do not extend either half-width.
        def normal(j):
            u,v=lane.p[j]-lane.p[j-1],lane.p[j+1]-lane.p[j]
            axis=u/abs(u)+v/abs(v)
            return axis*(.5j*lane.width/abs(axis)) if abs(axis)>1.96 else h
        if i:
            r=normal(i)
            a,d=p+r,p-r
        if i+2<len(lane.p):
            r=normal(i+1)
            b,c=q+r,q-r
    lo, hi = lane.z[i:i+2]
    for start, end, across, z, dz in ((a,b,d,lo,hi-lo), (c,d,b,hi,lo-hi)):
        u, v = end-start, across-start
        det = u.real*v.imag-u.imag*v.real
        if abs(det)<1e-8:
            continue
        # Barycentric coordinates. Only the apex differs in height.
        dx, dy = v.imag/det, -v.real/det
        yield (start.real, start.imag, dx, dy, -u.imag/det, u.real/det,
               z, dz, dx*dz, dy*dz)


def _edges(lane, i, f):
    """Directed outer edges where the nominal centre offset can be inaccurate."""
    outline = getattr(lane,'polygon',None)
    if (not outline or len(outline)!=2*len(lane.p) or
            lane.group in (0,65535) or lane.flags & 512):
        return
    for sign,start,end in ((1,i,i+1),(-1,-i-1,-i-2)):
        point = complex(*outline[start])
        delta = complex(*outline[end])-point
        if abs(delta)>.1 and (delta/f).real>.995*abs(delta):
            yield point,delta,sign,lane,i


class Scene:
    """Lazy, deck-aware surface from a read-only independent.network.Network.

    z is estimated surface elevation. tolerance bounds the vertical search.
    A strip follows the observer's positive-left convention. The caller
    supplies the tangent and can repeat the query with interleaved origins.
    """
    def __init__(self, net, *, surveys=(), observations=None, static_fields=()):
        self.net = net
        self._tiles = {}
        self._joins = {}
        self._segments = {}
        self.surveys = tuple(surveys)
        self.observations = observations
        self.static_fields = tuple(static_fields)
        # Native polygon half widths are 2.5 or 5 m. Synthetic lanes may vary.
        self.radius = max((l.width*.5 for l in net.lanes.values()),default=0.)+.56

    triangles = staticmethod(_triangles)

    def _tile(self, index):
        x, y = index
        centre = complex(x+.5,y+.5)*_TILE
        reach = self.radius + _TILE/2
        delta = complex(reach, reach)
        candidates, ends, sides, edges = [], [], [], []
        seen = set()
        for cell in self.net.cells(centre-delta, centre+delta):
            for key in self.net.grid.get(cell, ()):
                if key in seen:
                    continue
                seen.add(key)
                lane_id, i = key
                lane = self.net.lanes[lane_id]
                a, b = lane.p[i], lane.p[i+1]
                d = b-a
                t = min(1.,max(0.,((centre-a)/d).real))
                if abs(centre-a-t*d) > .5*lane.width+_TILE*.707107+.56:
                    continue
                f = d/abs(d)
                if i == len(lane.p)-2:
                    for leave, target, entry in self.net.next.get(lane_id,()):
                        if lane.length-leave>.1 or entry>.1:
                            continue
                        other = self.net.lanes[target]
                        g = other.p[1]-other.p[0]
                        g /= abs(g)
                        if (abs(b-other.p[0])<=.4 and abs(lane.z[-1]-other.z[0])<=.1
                                and (g/f).real>.92):
                            ends.append((b,f,lane.width/2,lane.z[-1],other.p[0],g,
                                         other.width/2,other.z[0]))
                if lane.group not in (0, 65535) and not lane.flags & (32|512):
                    sides.append((a,f,abs(d),lane.width/2,lane.z[i],
                                 (lane.z[i+1]-lane.z[i])/abs(d),lane.group,lane.id))
                if key not in self._segments:
                    self._segments[key] = (tuple(self.triangles(lane,i)), tuple(_edges(lane,i,f)))
                tris,borders = self._segments[key]
                candidates.extend(tris)
                edges.extend(borders)
        self._tiles[index] = candidates
        self._joins[index] = ends,sides,edges
        return candidates

    def _seam(self, index, p, z, tolerance):
        """Close small cracks between compatible polygons only.

        A tangent change between linked end caps leaves a wedge even if the
        centrelines touch. Opposing traffic strips may conceal a median.
        Neither interpolation adds an edge to the routing graph.
        """
        ends,sides,edges = self._joins[index]
        chosen = None
        for a,f,r,h,b,g,s,k in ends:
            u = (p-a)/f
            if not 0<=u.real<=.55 or abs(u.imag)>r:
                continue
            v = (p-b)/g
            gap = u.real-v.real
            if v.real>0 or gap>.55 or abs(v.imag)>s:
                continue
            elevation = h+(k-h)*u.real/max(gap,1e-8)
            if abs(z-elevation)<=tolerance:
                chosen = elevation,0.
                tolerance = abs(z-elevation)
        near = []
        for a,f,length,r,h,grade,group,lane in sides:
            u = (p-a)/f
            if not 0<=u.real<=length or not r<=abs(u.imag)<=r+.25:
                continue
            dx = abs(u.imag)-r
            surface = h+grade*u.real
            for key,other,g,y,k,dy in near:
                if (key!=group or other==lane or (g/f).real<.985 or y*u.imag>=0
                        or abs(k-surface)>.1 or dx+dy>.25):
                    continue
                elevation = surface+(k-surface)*dx/max(dx+dy,1e-8)
                if abs(z-elevation)<=tolerance:
                    chosen = elevation,0.
                    tolerance = abs(z-elevation)
            near.append((group,lane,f,u.imag,surface,dx))
        if chosen is not None:
            return chosen

        # Only fill sub-3 cm cracks between facing, same-direction native
        # polygon edges of a single group. Never bridge a median, a deck
        # change, a connector mouth or the exterior of a lone polygon.
        near = []
        for a,d,sign,lane,i in edges:
            q = (p-a)/d
            if not 0<=q.real<=1:
                continue
            dx = sign*q.imag*abs(d)
            if not 0<=dx<=.03:
                continue
            h = lane.z[i]+q.real*(lane.z[i+1]-lane.z[i])
            for other,v,side,k,dy in near:
                if (other.id==lane.id or other.group!=lane.group or sign==side or
                        (other.flags^lane.flags)&32 or dx+dy>.03 or abs(k-h)>.02 or
                        (v/d).real<.995*abs(v/d)):
                    continue
                elevation = h+(k-h)*dx/max(1e-8,dx+dy)
                if abs(elevation-z)<=min(.45,tolerance):
                    chosen = elevation,0.
                    tolerance = abs(elevation-z)
            near.append((lane,d,sign,h,dx))
        return chosen

    def _sample(self, p, f, z, tolerance, strip=False):
        if not (isfinite(z) and isfinite(p.real) and isfinite(p.imag)):
            return _MISSING
        if self.surveys:
            observation = self._recorded(p,f,z,tolerance)
            if observation is not None:
                return observation
        if self.observations:
            observation = self.observations.sample(p,f,z,tolerance,strip)
            if observation is not None:
                return observation
        index = floor(p.real/_TILE), floor(p.imag/_TILE)
        triangles = self._tiles.get(index)
        if triangles is None:
            triangles = self._tile(index)
        sample = _MISSING
        closest = tolerance
        for x,y,u,v,a,b,h,dz,gx,gy in triangles:
            dx,dy = p.real-x,p.imag-y
            station = dx*u+dy*v
            if station < -1e-6 or station > 1.000001:
                continue
            edge = dx*a+dy*b
            if edge < -1e-6 or station+edge > 1.000001:
                continue
            height = h+station*dz
            error = abs(z-height)
            if error <= closest:
                closest = error
                # Matches the observer's minimum normal.z of 0.89.
                sample = ((-998.,0.) if gx*gx+gy*gy >= 1/.89**2-1 else
                          (height, gy*f.real-gx*f.imag))
        if sample is _MISSING or closest>1.5:
            sample = self._seam(index,p,z,closest) or sample
        if self.observations:
            return self.observations.refine(p,f,z,tolerance,sample)
        return sample

    def ground(self, p, z, tolerance=5.04):
        return self._sample(p, 1., z, tolerance)[0]

    def strip(self, p, f, z, pitch=1.6, tolerance=5.04):
        step = f*(pitch*1j)
        return [self._sample(p+k*step, f, z, tolerance,True) for k in range(-4,5)]

    def _recorded(self, p, f, z, tolerance):
        # Stationary survey exports from independent.surface.Surface.
        # A return on another deck must not mask a valid lower deck.
        observed = None
        closest = min(1.5,tolerance)
        for surface in self.surveys:
            index = surface.index(p)
            if index < 0:
                continue
            cell = surface.cells[index]
            if len(cell)<3:
                if observed is None and abs(surface.z-z)<1.5:
                    observed = _MISSING
                continue
            h,nx,ny = cell[:3]
            if abs(h-z)>closest:
                continue
            closest = abs(h-z)
            if index in surface.blocked and index not in surface.steps:
                observed = (-997.,0.)
                continue
            if nx*nx+ny*ny >= 1-.89**2:
                observed = (-998.,0.)
                continue
            nz = (1-nx*nx-ny*ny)**.5
            q = p-surface.point(index)
            observed = h-(nx*q.real+ny*q.imag)/nz, (nx*f.imag-ny*f.real)/nz
        return observed
