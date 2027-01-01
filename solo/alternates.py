"""Optional last-chance directed route through one tight junction.

This never changes connectivity or the destination. The lane polygons
can veto a proposed reference. They cannot grant real-world clearance.
"""
from bisect import bisect_left
from cmath import phase, exp
from math import ceil, cos, copysign, tan, isfinite

from network import reference
from scene import Scene


def dense(geometry):
    """Bound the spacing of the blend anchors on sparse approach roads."""
    out=[]
    for (p,h,i),(q,z,_) in zip(geometry,geometry[1:]):
        count=max(1,ceil(abs(q-p)/1.5))
        for k in range(count):
            out.append((p+(q-p)*k/count,h+(z-h)*k/count,i))
    out.append(geometry[-1])
    return out


def fillet(geom,lane,radius,inset,runway=28):
    """Tangent circular arc with quintic lateral approach and departure."""
    indices=[j for j,(_,_,i) in enumerate(geom) if i==lane.id]
    if not indices or indices[-1]-indices[0]+1!=len(indices):
        raise ValueError('missing or repeated junction')
    f,g=lane.at(0)[2],lane.at(lane.length)[2]
    turn=phase(g/f)
    if not 1.2<abs(turn)<2.7:
        raise ValueError('no stable tangent intersection')
    # Intersect the entry and exit tangent lines. Compare the radial cut
    # with the native apex rather than cutting straight across the corner.
    vertex=lane.p[0]+f*(((lane.p[-1]-lane.p[0])/g).imag/(f/g).imag)
    axis=f*exp(.5j*turn)*copysign(1,turn)*1j
    apex=min(((geom[i][0]-vertex)/axis).real for i in indices)
    cosine=cos(turn/2)
    shift=radius*(1/cosine-1)-apex-inset
    d=radius*tan(abs(turn)/2)
    entry=vertex-axis*shift-f*d
    leave=vertex-axis*shift+g*d
    centre=vertex+axis*(radius/cosine-shift)
    mid=min(indices,key=lambda j:abs(((geom[j][0]-vertex)/axis).imag))
    a=b=mid
    while a>0 and ((entry-geom[a][0])/f).real<runway:
        a-=1
    while b<len(geom)-1 and ((geom[b][0]-leave)/g).real<runway:
        b+=1
    p0,p1=geom[a][0],geom[b][0]
    if a>=mid or b<=mid or ((entry-p0)/f).real<7 or ((p1-leave)/g).real<7:
        raise ValueError('insufficient straight runway')

    points=[]
    def join(p,q,heading):
        n=ceil(abs(p-q)/1.5)
        offset=(q-p)/heading
        for k in range(n):
            u=k/n
            points.append(p+heading*complex(u*offset.real,u**3*(10+u*(6*u-15))*offset.imag))
    join(p0,entry,f)
    count=ceil(radius*abs(turn))
    points.extend(centre+(entry-centre)*exp(1j*turn*k/count) for k in range(count))
    join(leave,p1,g)
    # Preserve station order, lane labels and the measured deck profile.
    stations=[0.]
    for j in range(a,b):
        stations.append(stations[-1]+abs(geom[j][0]-geom[j+1][0]))
    distances=[0.]
    for p,q in zip(points,points[1:]+[p1]):
        distances.append(distances[-1]+abs(q-p))
    if abs(stations[-1]-distances[-1])>8:
        raise ValueError('excess path shortening or stretch')
    result=geom[:a]
    for q,t in zip(points,distances):
        x=t*stations[-1]/distances[-1]
        j=max(1,bisect_left(stations,x))
        _,h,i=geom[a+j-1]
        u=(x-stations[j-1])/max(1e-6,stations[j]-stations[j-1])
        result.append((q,h+u*(geom[a+j][1]-h),i))
    prefix=sum(abs(geom[j+1][0]-geom[j][0]) for j in range(a))
    return result+geom[b:],prefix,distances[-1]


def supported(net,scene,road,first,length):
    """Verify turn direction, actual curvature and static body support."""
    for j in range(max(1,int(first)-12),min(road.end,ceil(first+length)+12)):
        p,h,f=road.p[j],road.deck[j],road.f[j]
        chord=abs(road.p[j+1]-road.p[j-1])
        if chord<.4 or abs(phase(road.f[j+1]/road.f[j-1]))>.129*chord:
            return False
        # Only the original directed segment or its immediate neighbours
        # can witness the new centreline. Crossing roads are not witnesses.
        lanes=set(road.ids[max(0,j-6):j+7])
        if not any(m.lane in lanes and m.distance<=net.lanes[m.lane].width/2
                   for m in net.matches(p,h,3,.45,f)):
            return False
        # Demand both sides of the coarse 1.6 m sensor interval as well
        # as the rotated vehicle corners. Correct for longitudinal grade.
        for x in (-2.5,0,2.5):
            z=road.deck[min(road.end,max(0,j+round(x)))]
            for y in ((-1.25,0,1.25) if x else (-1.6,-1.25,0,1.25,1.6)):
                if abs(scene.ground(p+f*complex(x,y),z)-z)>.45:
                    return False
    # A one-metre station grid can alias a narrow gap at the inside
    # apex. Reject any fit whose interpolated centre or rotated body
    # loses a directed witness, either wheel margin or the sensor strip.
    def elevation(at):
        at=min(road.end,max(0,at))
        j=int(at)
        return road.deck[j]+(at-j)*(road.deck[min(j+1,road.end)]-road.deck[j])
    for j in range(max(1,int(first)-12),min(road.end,ceil(first+length)+12)):
        lanes=set(road.ids[max(0,j-6):j+7])
        angle=phase(road.f[j+1]/road.f[j])
        for n in range(1,10):
            t=n/10
            p=road.p[j]+t*(road.p[j+1]-road.p[j])
            f=road.f[j]*exp(1j*t*angle)
            if not any(m.lane in lanes and m.distance<=net.lanes[m.lane].width/2
                       for m in net.matches(p,elevation(j+t),3,.45,f)):
                return False
            for x in (-2.5,0,2.5):
                z=elevation(j+t+round(x))
                for y in ((-1.25,0,1.25) if x else (-1.6,-1.25,0,1.25,1.6)):
                    if abs(scene.ground(p+f*complex(x,y),z)-z)>.45:
                        return False
    return True


def tight_routes(net,s,speed,avoid=(),budget=1800):
    """Bounded fallback after ordinary directed alternatives are exhausted."""
    from routes import price,corner_line,opposing
    here=complex(s.x,s.y)
    pin=complex(s.gx,s.gy)
    heading=complex(s.fx,s.fy)
    if (not getattr(net,'tight',None) or not all(map(isfinite,
            (s.x,s.y,s.z,s.gx,s.gy,s.gz,s.fx,s.fy,speed))) or
            speed<=0 or abs(heading)<.85 or not any((s.gx,s.gy,s.gz))):
        return
    goals=net.matches(pin,s.gz,3.55,1.65)
    if not goals:
        return
    starts=net.matches(here,s.z-.42,4,1.25,heading)
    options=[]
    for start in starts[:3]:
        if start.distance>starts[0].distance+.85:
            continue
        for miss,dz,cost,parts in net.search(start,goals,set(avoid),budget,frontier=True):
            turns=[(i,a,b) for i,a,b in parts if i in net.tight]
            if len(turns)!=1:
                continue
            i,a,b=turns[0]
            lane=net.lanes[i]
            if a>.1 or lane.length-b>.1 or i in (parts[0][0],parts[-1][0]) or lane.flags&512:
                continue
            rank=price(net,parts,speed)+2*miss+dz+2*start.distance+5*start.angle
            options.append((rank,miss,cost,parts,i))
    if not options:
        return
    scene=Scene(net)
    options.sort()
    for rank,miss,cost,parts,i in options[:2]:
        # Bound detours caused by the only unfiltered connection being
        # a distant loop. An adjacent lane must still be reached explicitly.
        if cost>options[0][2]*1.5+75:
            continue
        points=dense(list(net.geometry(parts)))
        turns=sorted({k for k,_,_ in parts if net.lanes[k].flags&32})
        splits=sorted(set(net.splits(parts)))
        # Keep the existing choices first. On narrow elbows also try the
        # tighter tangent arc, a shorter blend and a wider range of apex
        # offsets. Each still needs full swept support after smoothing.
        for radius,inset,runway in ((9.25,1.5,28),(9.5,1.5,28),(9.25,2.,28),(10.,1.,28),
                                    (9.,1.5,28),(9.,2.75,28),(9.25,0.,28),(9.,1.5,14),
                                    (9.,1.25,14),(8.95,1.25,14)):
            try:
                geom,first,length=fillet(points,net.lanes[i],radius,inset,runway)
                road=reference(geom,pin,speed,turns,splits)
                corner_line(road,speed)
                road.project(here,heading,0)
                if not supported(net,scene,road,first,length):
                    continue
            except ValueError:
                continue
            head_on=opposing(net,road)
            yield road,dict(corner_line=1,opposing=head_on,parts=parts,junctions=turns,
                            splits=splits,pin=[s.gx,s.gy,s.gz],cost=cost,miss=miss,rank=rank,
                            fillet=[i,radius,inset],runway=runway,geometry=[[p.real,p.imag,z,k] for p,z,k in geom])


def short_exit(lane,target,leave,enter):
    """Check a sub-metre final tangent against the measured approaches."""
    if (not lane.flags&32 or target.flags&(32|128|512) or lane.flags&(128|512)
            or lane.id not in target.incoming or min(lane.width,target.width)<4.5
            or lane.length<12 or target.length<24 or abs(leave-lane.length)>.01
            or abs(enter)>.01 or lane.length-lane.s[-2]>1):
        return False
    p,h,f=lane.at(lane.length)
    q,z,g=target.at(0)
    if (abs(p-q)>.45 or abs(h-z)>.15 or not .65<abs(phase(g/f))<1.1
            or ((q-p)/g).real<-.05):
        return False
    # Reject a true kink, an opposing link or a split deck. The local
    # bearing must converge towards the departure bearing on both scales.
    for d,limit in ((5,.22),(10,.12)):
        a,u,_=lane.at(lane.length-d)
        b,v,_=target.at(d)
        if (min(abs(p-a),abs(b-q))<.94*d or abs(u-v)>.18*d
                or max(abs(phase((p-a)/g)),abs(phase((b-q)/g)))>limit):
            return False
    return True


class _JoinDeck(Scene):
    """A local graph projection only. Never used for measured returns.

    A pinched final polygon on a turning connector can have a near-vertical
    triangle even on a shallow centreline. Exclude only such triangles, and
    only after proving a second, continuous footprint on the same exit.
    """
    def __init__(self,net,source,target):
        super().__init__(net)
        self.source=source
        self.target=target
        self.axis=target.at(0)[2]
        self.folded=set()
        if not source.polygon or len(source.polygon)!=2*len(source.p):
            return
        for i in range(max(0,len(source.p)-3),len(source.p)-1):
            if abs(source.z[i+1]-source.z[i])>.12*abs(source.p[i+1]-source.p[i]):
                continue
            for triangle in Scene.triangles(source,i):
                x,y,u,v,a,b,_,_,gx,gy=triangle
                if gx*gx+gy*gy<1/.89**2-1:
                    continue
                det=u*b-v*a
                p=complex(x,y)
                vertices=(p,p+complex(b,-a)/det,p+complex(-v,u)/det)
                if all(abs(self.local(q).real)<3 for q in vertices):
                    self.folded.add(triangle)

    def local(self,p):
        return (p-self.source.p[-1])/self.axis

    def triangles(self,lane,i):
        for tri in Scene.triangles(lane,i):
            if lane is not self.source or tri not in self.folded:
                yield tri

    def band(self,lane,i,lo,hi):
        """Intersect both lateral bounds with the actual entry and exit caps."""
        if not lane.polygon or len(lane.polygon)!=2*len(lane.p):
            return
        faces=list(Scene.triangles(lane,i))
        if (len(faces)!=2 or any(gx*gx+gy*gy>.18**2 for *_,gx,gy in faces)
                or any(u*b>=v*a for _,_,u,v,a,b,*_ in faces)):
            return
        edges=[]
        for j in (i,i+1):
            a,b=(self.local(complex(*lane.polygon[k])) for k in (-1-j,j))
            if not a.imag<=lo<hi<=b.imag or abs((b-a).real)>.2*(b-a).imag:
                return
            edges.append([a.real+(y-a.imag)*(b-a).real/(b-a).imag for y in (lo,hi)])
        return edges

    def covers(self,road):
        if not self.folded:
            return True
        # Enclose every swept corner between each pair of samples. The
        # circular arc departs from its chord by r * (1 - cos(angle/2)).
        # Include the full sensor width even between wheel tracks.
        lo,hi=0.,0.
        for j in range(road.end):
            a,b=self.local(road.p[j]),self.local(road.p[j+1])
            if min(a.real,b.real)>6 or max(a.real,b.real)<-6:
                continue
            if min(abs(a),abs(b))>9:
                continue
            f,g=road.f[j],road.f[j+1]
            margin=3*(1-cos(.5*phase(g/f)))
            for p,h in ((a,f/self.axis),(b,g/self.axis)):
                width=2.5*abs(h.imag)+1.6*abs(h.real)+margin
                lo,hi=min(lo,p.imag-width),max(hi,p.imag+width)
        # The two caps are linear across this band. Overlap on both
        # sides proves there is no crack anywhere between them.
        end=self.band(self.target,0,lo,hi)
        if (not end or min(end[1])<3 or max(map(abs,end[0]))>1
                or self.source.group in (0,65535,None)):
            return False
        for enter,key,leave in self.net.prev[self.target.id]:
            lane=self.net.lanes[key]
            if (lane is self.source or lane.group!=self.source.group or not lane.flags&32
                    or lane.flags&(128|512) or enter>.01 or lane.length-leave>.01
                    or abs(lane.z[-1]-self.target.z[0])>.1
                    or (lane.at(lane.length)[2]/self.axis).real<.98
                    or abs(lane.at(lane.length-3)[1]-self.source.at(self.source.length-3)[1])>.2):
                continue
            start=self.band(lane,len(lane.p)-2,lo,hi)
            if start and max(start[0])<=-3 and all(0<=a-b<=.15 for a,b in zip(start[1],end[0])):
                return True
        return False


def connected_exit(net,s,result):
    """One explicitly linked, tangent-rejected exit on a long detour.

    A local graph view admits the link for a single search only. Retain
    the selected destination segment, fit the body through the join and
    pass the geometry to the normal live road and traffic planner.
    """
    from copy import copy
    from routes import alternatives,corner_line,conform,opposing
    road,plan=result
    if (s.planar>=.14 or plan['access'] or plan['stop_bound'] is not None
            or plan['kerb_bound'] is not None):
        return
    view=copy(net)
    view.next=net.next.copy()
    view.prev=net.prev.copy()
    joins=set()
    for lane in net.lanes.values():
        if not lane.flags&32 or lane.length-lane.s[-2]>1:
            continue
        for k,_,sharp,end,start in lane.exits:
            if sharp or k not in net.lanes or any(b==k for _,b,_ in net.next.get(lane.id,())):
                continue
            if short_exit(lane,net.lanes[k],end,start):
                joins.add((lane.id,k))
                view.next[lane.id]=[*view.next.get(lane.id,()),(lane.length,k,0.)]
                view.prev[k]=[*view.prev.get(k,()),(0.,lane.id,lane.length)]
    if not joins:
        return
    shorter=next(alternatives(view,s,37,budget=min(1800,road.end-500),retry=False),None)
    if not shorter:
        return
    _,meta=shorter
    parts=meta['parts']
    changed=[(a[0],b[0]) for a,b in zip(parts,parts[1:]) if (a[0],b[0]) in joins]
    if (len(changed)!=1 or meta['access'] or meta['stop_bound'] is not None
            or meta['kerb_bound'] is not None or meta['miss']>plan['miss']+.05
            or parts[-1]!=plan['parts'][-1]):
        return
    source,target=changed[0]
    pivot=net.lanes[source].p[-1]
    axis=net.lanes[target].at(0)[2]
    scene=_JoinDeck(net,net.lanes[source],net.lanes[target])
    geometry=dense(list(view.geometry(parts)))
    for shift in (0.,.4,-.4):
        def offset(p,key):
            if key not in (source,target):
                return p
            u=min(1.,max(0.,(abs(p-pivot)-4)/8))
            return p+1j*axis*shift*(1-u**3*(10+u*(6*u-15)))
        geom=[(offset(p,i),z,i) for p,z,i in geometry]
        try:
            r=reference(geom,road.goal,37,meta['junctions'],meta['splits'])
            corner_line(r,37,meta['alignment'])
            fitted=conform(r,37,geom)
            r.project(complex(s.x,s.y),complex(s.fx,s.fy),0)
        except ValueError:
            continue
        j=min(range(r.end),key=lambda i:abs(r.p[i]-pivot))
        if (r.end+500>=road.end or j<20 or j+20>=r.end or
                not scene.covers(r) or not supported(view,scene,r,j-6,12)):
            continue
        r.stop_bound=r.kerb_bound=None
        return r,dict(meta,geometry=[[p.real,p.imag,z,i] for p,z,i in geom],
                      conform=int(fitted),opposing=opposing(net,r))
