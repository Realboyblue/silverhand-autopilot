"""Compare directed approaches before committing and from a stationary recovery pose."""
from cmath import phase
from math import sqrt
from network import reference

KERB_APPROACH=25.
SPUR_APPROACH=5.


def launch_line(road,speed,alignment):
    """Blend a stopped heading into a bend without moving the goal or car."""
    if not alignment or road.end<40:
        return
    x,y,fx,fy=alignment
    origin=complex(x,y)
    f=complex(fx,fy)
    if not .85<abs(f)<1.05:
        return
    f/=abs(f)
    delta=(road.p[0]-origin)/f
    if (abs(delta.real)>1.5 or not .65<abs(delta.imag)<2 or
            not .18<abs(phase(road.f[0]/f))<.58):
        return
    # A smoothed network line extrapolates its first chord backward.
    # On a curved start this can rotate the first cross-section well
    # away from the wheel tracks. Keep a small centring error, leaving
    # the planner to prove actual support for both sides of the body.
    p=origin+1j*f*max(-.5,min(.5,delta.imag*.5))
    for n in (16,20,24):
        q,g=road.p[n],road.f[n]
        points=[]
        for j in range(n):
            t=j/n
            points.append((1-t)**2*((1+2*t)*p+j*f)+t*t*((3-2*t)*q+(j-n)*g))
        if any(abs(a-b)>1.6 for a,b in zip(points,road.p)):
            continue
        line=points+road.p[n:n+2]
        chords=[b-a for a,b in zip(line,line[1:])]
        if (any(not .75<abs(d)<1.15 for d in chords) or
                any(abs(phase(b/a))>.06*(abs(a)+abs(b))
                    for a,b in zip(chords,chords[1:]))):
            continue
        road.p[:n]=points
        road.tangents(speed)
        return n


def corner_line(road,speed,alignment=None):
    """Prevent Gaussian corner smoothing from clipping a tight inside kerb.

    Translate the apex along the exterior bisector, blending on both straights.
    A single displacement vector avoids shrinking the radius on the approach.
    The planner must still prove support and clearance along the new reference.
    """
    fixed=[]
    for i,k in enumerate(road.k):
        if (abs(k)<.054 or i<14 or i>road.end-14 or
                max(map(abs,road.k[i-10:i+11]))>abs(k) or
                fixed and i-fixed[-1]<24):
            continue
        delta=sum(road.k[i-9:i+10])
        if abs(delta)<.92:
            continue
        fixed.append(i)
        shift=-1j*road.f[i]*(1 if delta>0 else -1)*min(2.,max(0.,(abs(k)-.04)*24))
        radius=min(25,i,road.end-i)
        for j in range(i-radius+1,i+radius):
            u=max(0.,(abs(j-i)-5)/(radius-5))
            road.p[j]+=shift*(1-u**3*(10+u*(6*u-15)))
    if fixed:
        road.tangents(speed)
        if max(map(abs,road.k))>.129:
            raise ValueError('infeasible corner transition')
    launch_line(road,speed,alignment)
    return fixed


def price(net,parts,speed):
    # Estimate travel time using turn radii and junction occupancy. Include
    # merge time, but never infer that a parallel transfer will be clear.
    seconds=0.
    previous=None
    for lane,start,end in parts:
        edge=net.lanes[lane]
        if previous and (*previous,lane,start) in net.shifts:
            transition=net.shifts[(*previous,lane,start)]
            seconds+=abs(transition[-1][0]-transition[0][0])/min(speed,19)+1.5
        previous=lane,end
        length=end-start
        if length<=0:
            continue
        bend=abs(phase(edge.at(end)[2]/edge.at(start)[2]))
        cap=min(speed,sqrt(6.5*length/max(.001,bend)))
        if edge.flags & 32:
            cap=min(cap,16)
        seconds+=length/cap
        if edge.flags & 512:
            seconds+=1.
    return seconds


def parallel_bend(lane,b,other,station):
    """Check the paired stopping surface when the approach curves into it."""
    p,z,f=lane.at(b)
    direction=1 if (other.at(station)[2]/f).real>0 else -1
    # The approach may bend outside the final car length. Keep the
    # terminal tangent and the runout inside both measured lane spans.
    for x in range(-16,6):
        q,h,g=lane.at(b+x)
        if abs(phase(g/f))>.15:
            return False
        if x< -8:
            continue
        r,k,u=other.at(station+direction*x)
        separation=(r-q)/g
        if (abs(phase(g/f))>.055 or abs(phase(direction*u/g))>.055 or
                abs(h-k)>.12 or abs(separation.real)>.65 or
                abs(abs(separation.imag)-(lane.width+other.width)/2)>.05 or
                (abs(x)<=3 and abs(((q-p)/f).imag)>.14)):
            return False
    return True


def shared_boundary(lane,b,other,station):
    """Verify a common native polygon edge through the entire stop zone."""
    if (not lane.polygon or not other.polygon or min(lane.width,other.width)<4.9
            or lane.flags&(32|128|512) or other.flags&(32|128|512)
            or station<7 or station+8>other.length
            or not parallel_bend(lane,b,other,station)):
        return False
    def touches(polygon,p):
        for v,w in zip(polygon,polygon[1:]+polygon[:1]):
            a=complex(*v)
            d=complex(*w)-a
            if abs(d)>.01 and abs(p-a-d*max(0,min(1,((p-a)/d).real)))<.06:
                return True
        return False
    for x in range(-8,8):
        p,z,f=lane.at(b+x)
        q,h,g=other.at(station-x)
        if ((g/f).real>-.998 or abs(h-z)>.08 or
                abs(abs(q-p)-(lane.width+other.width)/2)>.05):
            return False
        seam=p+(q-p)*lane.width/(lane.width+other.width)
        if not (touches(lane.polygon,seam) and touches(other.polygon,seam)):
            return False
    return True


def adjacent_stop(net,parts,pin,goals,reachable):
    """A short parallel approach on one continuous deck. No lane crossing.

    Without an exact route require an independently verified common edge.
    The car must fit on its own side and the observer must later confirm the
    actual connected surface right through to the pin.
    """
    lane_id,a,b=parts[-1]
    lane=net.lanes[lane_id]
    if (lane.flags&32 or lane.group in (0,65535,None) or
            b-a<KERB_APPROACH or b+7>lane.length or lane.width<4.6):
        return
    p,z,f=lane.at(b)
    d=(pin-p)/f
    bound=min(1.25,lane.width/2-1.25)
    if abs(d.real)>.12 or abs(d.imag)-bound>3.78:
        return
    for match in goals:
        other=net.lanes[match.lane]
        if match.distance>.35 or other.flags&32 or lane.group!=other.group:
            continue
        # The pin can lie on the opposing half of one undivided road.
        # Only the inbound directed path is driven. Never insert a turn
        # or a lane transfer. The measured same-deck veto still applies.
        if match.lane not in reachable or min(match.station,other.length-match.station)<8:
            if not shared_boundary(lane,b,other,match.station):
                continue
        q,h,g=other.at(match.station)
        if (abs(h-z)>.12 or abs((g/f).imag)>.05 or
                abs(q-p)>(lane.width+other.width)*.5+.05):
            continue
        if (any(abs((lane.at(b+x)[2]/f).imag)>.04 for x in (-16,-8,5))
                and not parallel_bend(lane,b,other,match.station)):
            continue
        # Give the braking controller its normal runout. Preserve the
        # original pin as both the planner goal and the scoring origin.
        return parts[:-1]+[(lane_id,a,b+2.45)],bound


def spur_stop(net,parts,pin,goals):
    """Stop on the inbound half of a two-way dead end.

    The pin must lie on the matching outbound spline with no predecessor.
    Keep the vehicle inside its original lane. As with any parallel stop,
    the terminal scan must prove a continuous deck across to the pin.
    """
    lane_id,a,b=parts[-1]
    lane=net.lanes[lane_id]
    if (not lane.access_only or lane.group in (0,65535,None) or
            b-a<SPUR_APPROACH or b+7>lane.length or lane.width<4.9):
        return
    p,z,f=lane.at(b)
    if abs(((pin-p)/f).real)>.12:
        return
    for m in goals:
        other=net.lanes[m.lane]
        if (m.distance>.25 or abs(m.dz)>.35 or other.incoming or
                not other.access_only or other.group!=lane.group or
                m.station<7 or m.station+5>other.length):
            continue
        for j in (-5,0,5):
            p,z,g=lane.at(b+j)
            q,h,k=other.at(m.station-j)
            if (abs(h-z)>.15 or abs(phase(g/f))>.05 or (k/g).real>-.995 or
                    not 4.7<abs(q-p)<=(lane.width+other.width)*.5+.05):
                break
        else:
            return parts[:-1]+[(lane_id,a,b+2.45)],min(1.25,lane.width/2-1.25)


def paired_stop(net,parts,pin,goals,reachable,miss,dz):
    """Only a proved same-side approach can stop beside a strict lane."""
    if 3.55<miss<=5.03 and abs(dz)<.55:
        return (spur_stop(net,parts,pin,goals) or
                adjacent_stop(net,parts,pin,goals,reachable))


def kerb_stop(net,parts,pin):
    """Allow braking runout on a straight final lane beside a map pin."""
    lane_id,a,b=parts[-1]
    lane=net.lanes[lane_id]
    if lane.flags & (32|512) or b-a<KERB_APPROACH or b+7>lane.length or lane.width<4.6:
        return
    p,z,f=lane.at(b)
    d=(pin-p)/f
    bound=min(1.25,lane.width*.5-1.25)
    if abs(d.real)>.12 or abs(d.imag)-bound>3.55:
        return
    if any(abs(phase(lane.at(b+x)[2]/f))>.04 for x in (-16,-8,5)):
        return
    return parts[:-1]+[(lane_id,a,b+1.85)],bound


def terminal_candidate(net,parts,pin,miss,access):
    """Keep the strict pin or verify a bounded runout on its own approach."""
    if miss<=3.55:
        return parts,None
    if access and miss<=7.5:
        return kerb_stop(net,parts,pin)


def alternatives(net,s,speed,avoid=(),budget=11000,*,retry=True):
    pin=complex(s.gx,s.gy)
    here=complex(s.x,s.y)
    heading=complex(s.fx,s.fy)
    if abs(heading)<.85 or not any((s.gx,s.gy,s.gz)):
        raise ValueError('missing pose or destination')
    goals=net.matches(pin,s.gz,9,1.65)
    if not goals:
        raise ValueError('no directed approach at pin height')
    # A map click may be beside the lane. Only consider an access
    # approach when there is no strict projection on this deck. Never
    # turn an unreachable parallel lane into a shortcut to the pin.
    access=not any(m.distance<=3.55 for m in goals)
    starts=net.matches(here,s.z-.42,4,1.25,heading)
    if not starts:
        raise ValueError('departure manoeuvre required')
    options=[]
    adjacent=[]
    reachable=set()
    blocked=set(avoid)|getattr(net,"tight",set())
    for start in starts:
        # Overlapping records at junctions are valid alternatives. Do not
        # switch across parallel carriageways by simply moving the origin.
        if start.distance>starts[0].distance+.85:
            continue
        for miss,dz,cost,parts in net.search(start,goals,blocked-{start.lane},budget,frontier=True):
            if miss>(7.5 if access else 3.55):
                if not access and not avoid:
                    adjacent.append((miss,dz,cost,parts,start))
                continue
            reachable.add(parts[-1][0])
            eta=price(net,parts,speed)
            options.append((eta+2*miss+dz+2*start.distance+5*start.angle,miss,cost,parts,start,None))
    for miss,dz,cost,parts,start in adjacent:
        candidate=paired_stop(net,parts,pin,goals,reachable,miss,dz)
        if candidate:
            parts,bound=candidate
            rank=price(net,parts,speed)+2*miss+dz+2*start.distance+5*start.angle+20
            options.append((rank,miss,cost,parts,start,bound))
    # For access-only pins prefer a lane within the combined 2 m
    # tracking and 4 m arrival limits before a cheaper distant survey.
    # This is ordering only. A projection cannot prove a supported stop.
    options.sort(key=lambda x:(access and x[1]>6,x[:4]))
    found=False
    for result in _references(net,s,speed,pin,access,options):
        found=True
        yield result
    if found or not retry:
        return
    # One more shortest-path tree for the first failed direct approach.
    # Keep the same origin, terminal projection, closures and distance
    # budget. Never retry an extended or paired stop as a direct route.
    for _,miss,_,failed,start,bound in options:
        if bound is not None or len(failed)<2:
            continue
        target=next(g for g in goals if g.lane==failed[-1][0])
        for _,dz,cost,parts in net.search(start,[target],blocked-{start.lane},budget,
                                         frontier=True,deviate=failed):
            rank=price(net,parts,speed)+2*miss+dz+2*start.distance+5*start.angle
            yield from _references(net,s,speed,pin,access,[(rank,miss,cost,parts,start,None)])
            break
        return


def _references(net,s,speed,pin,access,options):
    here=complex(s.x,s.y)
    heading=complex(s.fx,s.fy)
    for rank,miss,cost,parts,start,bound in options:
        # Direct driving may still survey for an accessible stop. Never
        # use that speculative survey to authorize an off-road departure.
        parts,kerb=terminal_candidate(net,parts,pin,miss,access) or (parts,None)
        geom=list(net.geometry(parts))
        turns=sorted({lane for lane,_,_ in parts if net.lanes[lane].flags&32})
        splits=sorted(set(net.splits(parts)))
        try:
            road=reference(geom,pin,speed,turns,splits)
            if access:
                offset=(pin-road.p[-1])/road.f[-1]
                if abs(offset.real)>(2.2 if kerb else 1.5) or abs(offset.imag)>7.5:
                    continue
                road.access=True
            alignment=([s.x,s.y,s.fx,s.fy] if s.planar<.14 and start.angle<.15
                       and start.distance<2 else None)
            corner_line(road,speed,alignment)
            fitted=conform(road,speed,geom)
            road.project(here,heading,0)
        except ValueError:
            continue
        head_on=opposing(net,road)
        road.stop_bound=bound
        road.kerb_bound=kerb
        yield road,dict(access=access,stop_bound=bound,kerb_bound=kerb,conform=int(fitted),corner_line=1,alignment=alignment,opposing=head_on,parts=parts,junctions=turns,splits=splits,pin=[s.gx,s.gy,s.gz],
                        cost=cost,miss=miss,rank=rank,
                        geometry=[[p.real,p.imag,z,i] for p,z,i in geom])


def linked_turns(net,parts):
    """Find tight opposing junctions without room for a car to settle."""
    previous=None
    gap=0.
    for lane,a,b in parts:
        edge=net.lanes[lane]
        if not edge.flags&32:
            gap+=b-a
            continue
        angle=phase(edge.at(b)[2]/edge.at(a)[2])
        if abs(angle)>=1. and previous and angle*previous[1]<0 and gap<10:
            yield previous[0]
        previous=(lane,angle) if abs(angle)>=1. else None
        gap=0.


def rolling_time(road):
    # One-metre reference speeds already anticipate braking. Include
    # acceleration out of each bend instead of pricing length alone.
    speed=seconds=0.
    for limit in road.limit[1:]:
        following=min(limit,sqrt(speed*speed+10.))
        seconds+=2/max(.1,speed+following)
        speed=following
    return seconds


def separate_turns(net,s,speed,budget,result):
    road,plan=result
    link=next(linked_turns(net,plan['parts']),None)
    if link is None:
        return result
    # One additional graph search, only at a stopped start. A near tie
    # favours fewer turns with space to react to a blocked connector.
    alt=next(alternatives(net,s,speed,(link,),budget,retry=False),None)
    if not alt:
        return result
    other,spec=alt
    if (other.end>road.end*1.25 or spec['miss']>plan['miss']+.05
            or any(spec[k]!=plan[k] for k in ('access','stop_bound','kerb_bound'))
            or spec['parts'][-1]!=plan['parts'][-1]
            or link in other.ids or next(linked_turns(net,spec['parts']),None) is not None
            or len(spec['junctions'])>=len(plan['junctions'])):
        return result
    if rolling_time(other)<=1.03*rolling_time(road):
        return alt
    return result


def isolated_descent(net,parts):
    """Find a sustained steep section with no mapped parallel lane."""
    candidates=getattr(net,'single_lanes',())
    worst=None
    longest=0
    for key,a,b in parts[1:-1]:
        if key not in candidates or b-a<60:
            continue
        lane=net.lanes[key]
        run=0
        _,z,_=lane.at(a)
        for n in range(1,int((b-a)/5)+1):
            p,h,f=lane.at(a+n*5)
            # A missing group sibling alone does not establish isolation.
            # Check other same-direction streets on this deck as well.
            if (z-h>.12*5 and not any(m.lane!=key and 3<m.distance<=6.5 and m.angle<.2
                    for m in net.matches(p,h,6.5,.45,f))):
                run+=5
                if run>=60 and run>longest:
                    longest,worst=run,key
            else:
                run=0
            z=h
    return worst


def avoid_descent(net,s,speed,budget,result):
    """One bounded comparison before leaving a stopped car's current lane."""
    road,plan=result
    parts=plan['parts']
    key=isolated_descent(net,parts)
    if key is None or key in (parts[0][0],parts[-1][0]):
        return result
    # Preserve every terminal constraint and the original launch lane.
    # A late change has no value if it swaps one bottleneck for another.
    budget=min(budget,1.25*plan['cost'])
    alt=next(alternatives(net,s,speed,(key,),budget,retry=False),None)
    if alt is None:
        return result
    other,spec=alt
    route=spec['parts']
    terminal,_,stop=parts[-1]
    if (other.end>road.end*1.25 or key in other.ids
            or route[0][:2]!=parts[0][:2] or route[-1][0]!=terminal or route[-1][2]!=stop
            or any(spec[k]!=plan[k] for k in ('pin','miss','access','stop_bound','kerb_bound'))
            or next(linked_turns(net,route),None) is not None
            or isolated_descent(net,route) is not None
            or rolling_time(other)>1.25*rolling_time(road)):
        return result
    return alt


def launch_merge(net,s,speed,result):
    """Stopped, directed launch on contiguous straight sibling polygons only."""
    from copy import copy
    from collections import ChainMap
    road,plan=result
    if s.planar>=.14 or plan.get('access') or plan.get('stop_bound') or plan.get('kerb_bound'):
        return
    p=complex(s.x,s.y)
    f=complex(s.fx,s.fy)
    start=net.matches(p,s.z-.42,4,1.25,f)[0]
    a=net.lanes[start.lane]
    if (start.angle>.07 or start.distance>.75 or a.flags&(32|128|512) or
        a.group in (None,0,65535) or len(a.p)!=2 or len(a.polygon or ())!=4 or
        not 21.5<=a.length-start.station<38):
        return
    begin=start.station+1
    span=min(26,a.length-begin-2.5)
    origin,z,axis=a.at(begin)
    if abs(a.z[-1]-a.z[0])>.03*a.length:
        return
    for m in net.matches(origin,z,5.5,.12,axis):
        b=net.lanes[m.lane]
        if (not 4.35<m.distance<=5.2 or m.angle>.003 or m.station<2 or
            b.group!=a.group or b.flags&(32|128|512) or min(a.width,b.width)<4.5 or
            len(b.p)!=2 or len(b.polygon or ())!=4 or m.station+span>b.length-2.45):
            continue
        # Both endpoints of one long edge coincide. Live clearance still required.
        shared=[complex(*v) for v in a.polygon
                if any(abs(complex(*v)-complex(*w))<.02 for w in b.polygon)]
        if len(shared)!=2 or abs(abs(shared[1]-shared[0])-a.length)>.1:
            continue
        samples=[]
        for j in range(21):
            t=j/20
            q,h,g=a.at(begin+span*t)
            r,z,_=b.at(m.station+span*t)
            d=(r-q)/g
            if abs(d.real)>.1 or abs(z-h)>.12 or abs(abs(d.imag)-(a.width+b.width)*.5)>.1:
                break
            u=t**3*(10+t*(6*t-15))
            samples.append((q+u*(r-q),h+u*(z-h),a.id if j<10 else b.id))
        else:
            target=m.station+span
            trial=copy(net)
            trial.next=ChainMap({a.id:[(begin,b.id,target)]},net.next)
            trial.shifts=ChainMap({(a.id,begin,b.id,target):samples},net.shifts)
            for proposal in alternatives(trial,s,speed,budget=road.end-430,retry=False):
                other,spec=separate_turns(trial,s,speed,road.end-430,proposal)
                if (other.end+500>road.end or spec['miss']>plan['miss']+.05 or
                    spec.get('stop_bound') or spec.get('kerb_bound') or
                    spec['parts'][0][0]!=a.id or len(spec['parts'])<2 or
                    spec['parts'][1][0]!=b.id or abs(other.p[0]-p)>1.15 or
                    abs(phase(other.f[0]/f))>.16 or
                    max(map(abs,other.k[:int(span)]))>.08):
                    continue
                spec['launch_merge']=True
                return other,spec


def delayed_merge(net,s,speed,result):
    """Take the inside connector and return to the requested lane downstream.

    Only reconsider a penalized outside right-angle turn at a stopped
    departure. Both links and the later shift must already be in the
    directed graph. This creates a reference, never clearance to move.
    """
    road,plan=result
    if (speed!=37 or s.planar>=.14 or plan['access'] or plan['stop_bound'] is not None
            or plan['kerb_bound'] is not None or not net.shifts):
        return result
    parts=plan['parts']
    for j in range(1,len(parts)-2):
        src,_,end=parts[j-1]
        turn,entry,exit=parts[j]
        lane,begin,finish=parts[j+1]
        arm=net.lanes[turn]
        outer=net.lanes[lane]
        if ((arm.flags & (32|512))!=(32|512) or begin>.01 or entry>.01
                or abs(exit-arm.length)>.01
                or outer.flags&(32|128|512) or outer.group in (None,0,65535)
                or finish<130 or outer.width<4):
            continue
        angle=phase(arm.at(exit)[2]/arm.at(0)[2])
        if not 1.23<abs(angle)<1.88:
            continue
        for at,other,start in net.next[src]:
            link=net.lanes[other]
            if (at!=end or start>.01 or not (link.flags&32) or link.flags&(128|512)
                    or link.width<4 or not .72*exit<link.length<exit):
                continue
            for last,inner,first in net.next[other]:
                sibling=net.lanes[inner]
                if (abs(last-link.length)>.01 or first>.01 or inner==lane or sibling.group!=outer.group
                        or sibling.width<4 or sibling.flags&(32|128|512)):
                    continue
                p,z,f=outer.at(0)
                q,h,g=sibling.at(0)
                delta=(q-p)/f
                if (abs(h-z)>.35 or abs(phase(g/f))>.13 or abs(delta.real)>1.5
                        or not 3.5<abs(delta.imag)<5.6 or angle*delta.imag<=0):
                    continue
                for a,target,b in net.next[inner]:
                    if (target!=lane or a<38 or b>finish-25 or
                            (inner,a,lane,b) not in net.shifts or
                            abs(net.shifts[inner,a,lane,b][-1][0]-net.shifts[inner,a,lane,b][0][0])<45):
                        continue
                    path=parts[:j]+[(other,start,last),(inner,first,a),(lane,b,finish)]+parts[j+2:]
                    starts=net.matches(complex(s.x,s.y),s.z-.42,4,1.25,complex(s.fx,s.fy))
                    origin=next((m for m in starts if m.lane==parts[0][0]),None)
                    if origin is None:
                        return result
                    eta=price(net,path,speed)-price(net,parts,speed)
                    option=(plan['rank']+eta,plan['miss'],plan['cost'],path,origin,None)
                    alt=next(_references(net,s,speed,complex(s.gx,s.gy),False,[option]),None)
                    if (alt and alt[1]['parts'][-1]==parts[-1] and
                            alt[1]['kerb_bound'] is None and alt[0].end<=road.end+3 and
                            rolling_time(alt[0])<=rolling_time(road)+1.5):
                        return alt
                    return result
    return result


def select(net,s,speed,avoid=(),bike=False):
    from alternates import tight_routes
    # Search local trips first. Expand only if the first connected
    # options cannot produce a physically trackable reference.
    for budget in (1800,4200,11000):
        for result in alternatives(net,s,speed,avoid,budget,retry=budget==11000):
            if result[0].end>max(1300,2.5*abs(complex(s.x-s.gx,s.y-s.gy))) and not avoid:
                # An overlong route can be a side effect of blocking a
                # tight connection. Try a verified forward arc before
                # committing to a turnaround with unknown local clearance.
                shortcut=None if bike else launch_merge(net,s,speed,result)
                if shortcut is not None:
                    return shortcut
                if speed==37 and not bike and s.planar<.14:
                    from alternates import connected_exit
                    joined=connected_exit(net,s,result)
                    if joined is not None:
                        return joined
                for short in tight_routes(net,s,speed,avoid):
                    if short[0].end+650<result[0].end:
                        return short
                from reversal import approach,room
                for alt in approach(net,s,speed,avoid):
                    if alt[0].end+650<result[0].end and room(net,alt[0],bike):
                        return alt
            if not (avoid or bike or s.planar>=.14):
                result=separate_turns(net,s,speed,budget,result)
                result=avoid_descent(net,s,speed,budget,result)
                return delayed_merge(net,s,speed,result)
            return result
    for result in tight_routes(net,s,speed,avoid):
        return result
    raise ValueError('no connected approach within arrival gate')


def link_merges(net):
    """Add directed, metre-sampled transitions where the original 48 m
    grid can skip the final available lane change. Clearance remains live.
    """
    from collections import defaultdict
    # A hairpin with a metre-scale radius can monopolize the shortest
    # path tree and then fail the curvature test. Check suspect turns
    # with the actual path filter and tangent extensions before search.
    from path import Path
    net.tight=set()
    for lane in net.lanes.values():
        if not lane.flags&32:
            continue
        f=lane.at(0)[2]
        g=lane.at(lane.length)[2]
        if abs(phase(g/f))<1.55:
            continue
        try:
            arc=Path([lane.p[0]-24*f,*lane.p,lane.p[-1]+24*g],24,network=True)
            if max(map(abs,arc.k))<=.129:
                continue
        except ValueError:
            pass
        net.tight.add(lane.id)
    groups=defaultdict(list)
    for lane in net.lanes.values():
        if lane.group not in (0,65535) and not lane.flags & (32|128|512) and lane.length>=42:
            groups[lane.group].append(lane)
    net.single_lanes={group[0].id for key,group in groups.items()
                      if key is not None and len(group)==1 and group[0].width<=5.5}
    count=0
    for group in groups.values():
        for a in group:
            for b in group:
                if a is b or abs(a.length-b.length)>.1*a.length:
                    continue
                for start in range(4,int(a.length)-37,14):
                    points=[]
                    for j in range(0,35,2):
                        t=j/34
                        p,z,f=a.at(start+j)
                        station=(start+j)*b.length/a.length
                        q,h,g=b.at(station)
                        d=(q-p)/f
                        if (not 3.3<abs(d.imag)<5.6 or abs(d.real)>1.55 or
                            abs(z-h)>.42 or abs(phase(g/f))>.13):
                            break
                        blend=t**3*(10+t*(6*t-15))
                        points.append((p+blend*(q-p),z+blend*(h-z),a.id if j<17 else b.id))
                    else:
                        key=(a.id,start,b.id,station)
                        if key in net.shifts:
                            continue
                        net.shifts[key]=points
                        net.next[a.id].append((start,b.id,station))
                        net.prev[b.id].append((station,a.id,start))
                        count+=1
    return count


def opposing(net,road):
    """Nearest mapped head-on lane on each flank, sampled up to 12 m apart."""
    blocked={-1:[],1:[]}
    for j in range(0,road.end+1,12):
        p,h,f=road.p[j],road.deck[j],road.f[j]
        for m in net.matches(p,h,6.4,.6):
            q,_,g=net.lanes[m.lane].at(m.station)
            d=(q-p)/f
            if 2.7<abs(d.imag)<6.35 and abs(d.real)<2 and (g/f).real<-.78:
                blocked[1 if d.imag>0 else -1].append(j)
    road.opposing=blocked
    return blocked


def conform(road,speed,geometry):
    """Keep well-resolved native arcs centred through successive bends.

    Blend only on locally regular segments of the supplied lane, away
    from splits and turn connectors. Preserve the deck, lane IDs and the
    original destination. This is a reference, never proof of clearance.
    """
    from path import Path
    if road.end<45 or max(map(abs,road.k))<.018:
        return False
    try:
        native=Path([p for p,_,_ in geometry],speed,sigma=1.5,network=True)
    except ValueError:
        return False
    if native.end!=road.end:
        return False
    # Break the blend at sharp kinks, steering discontinuities, abrupt
    # transitions, ambiguous junctions and excessive displacement.
    n=road.end
    weight=[0.]*(n+1)
    # A sharp discontinuity can leave the approach displaced even when
    # the apex itself is unchanged. Keep the entire braking approach and
    # a full transition on either side of an unresolved corner.
    excluded=set()
    for j,k in enumerate(native.k):
        if abs(k)>.113:
            excluded.update(range(max(0,j-32),min(n+1,j+33)))
    for j in range(10,n-9):
        if (j in excluded or road.junction[j]==0 or abs(road.p[j]-native.p[j])>1.5
                or abs(native.k[j])>.107):
            continue
        a,b=native.p[j]-native.p[j-1],native.p[j+1]-native.p[j]
        if .94<abs(a)<1.04 and .94<abs(b)<1.04 and abs(phase(b/a))<=.113:
            weight[j]=1.
    # Avoid kinks when tapering back to the wider Gaussian.
    for j in range(1,n):
        weight[j]=min(weight[j],weight[j-1]+1/16)
    for j in range(n-1,0,-1):
        weight[j]=min(weight[j],weight[j+1]+1/16)
    pts=[]
    for a,b,u in zip(road.p,native.p,weight):
        pts.append(a+(b-a)*(u**3*(10+u*(6*u-15))))
    if max(abs(p-q) for p,q in zip(pts,road.p))<.18:
        return False
    old=road.p
    road.p=pts
    try:
        road.tangents(speed)
        if max(map(abs,road.k))<=.129:
            return True
    except ValueError:
        pass
    road.p=old
    road.tangents(speed)
    return False
