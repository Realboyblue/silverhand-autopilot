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
