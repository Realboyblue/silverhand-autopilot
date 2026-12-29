"""Plan a measured turnaround when the marker belongs to the opposite lane."""
from network import reference
from routes import corner_line,opposing


def approach(net,s,speed,avoid,budget=1800):
    pin,origin=complex(s.gx,s.gy),complex(s.x,s.y)
    direction=complex(s.fx,s.fy)
    goals=net.matches(pin,s.gz,6,.95)
    if not goals or goals[0].distance>1.5:
        return
    target=goals[0]
    inbound=net.lanes[target.lane]
    if inbound.group in (0,65535) or inbound.flags&(32|512) or target.station<22:
        return
    for near in goals[1:]:
        lane=net.lanes[near.lane]
        if (lane.group!=inbound.group or lane.flags&(32|512)
                or lane.length-near.station<26 or not 3.8<near.distance<6):
            continue
        extra=min(48,lane.length-near.station-1,target.station-1)
        # Verify opposing tangents, spacing and elevation along the
        # entire candidate. Actual ground and occupancy are checked at rest.
        for j in range(0,int(extra)+1,3):
            p,z,f=lane.at(near.station+j)
            q,h,g=inbound.at(target.station-j)
            if not (3.5<abs(p-q)<6.5 and (g/f).real<-.93 and abs(z-h)<.35):
                break
        else:
            starts=net.matches(origin,s.z-.42,4,1.25,direction)
            for start in starts[:2]:
                if start.distance>starts[0].distance+.85:
                    continue
                for _,_,cost,parts in net.search(start,[near],set(avoid)|getattr(net,"tight",set()),budget,frontier=True):
                    parts=parts[:-1]+[(lane.id,parts[-1][1],near.station+extra)]
                    geom=list(net.geometry(parts))
                    turns=sorted({i for i,_,_ in parts if net.lanes[i].flags&32})
                    splits=sorted(set(net.splits(parts)))
                    try:
                        road=reference(geom,pin,speed,turns,splits)
                        corner_line(road,speed)
                        road.project(origin,direction,0)
                    except ValueError:
                        continue
                    road.reverse_lane=target.lane
                    yield road,dict(corner_line=1,opposing=opposing(net,road),parts=parts,
                        junctions=turns,splits=splits,pin=[s.gx,s.gy,s.gz],reverse_lane=target.lane,
                        cost=cost+extra,miss=near.distance,
                        geometry=[[p.real,p.imag,z,i] for p,z,i in geom])


def room(net,road,bike):
    """Reject a reversal in a narrow mapped corridor before taking the detour.

    The smallest nominal three-arc manoeuvres using departure.arc, the
    three reverse-step limit and open_pose discs span roughly 11 m for
    cars or 7.5 m for bikes. This is only a veto. The stopped survey,
    directed exit, hybrid search and live occupancy checks still apply.
    """
    p,z,f=road.p[-1],road.deck[-1],road.f[-1]
    target=net.lanes[road.reverse_lane]
    # A short motorcycle can begin its turn at a segment boundary.
    # Junction polygons beyond it may belong to a different group.
    # Check the inbound width right up to the stop and require the
    # measured survey to cover the rest of the turn in either vehicle.
    for along in ((-6,-3,0,1) if bike else (-3,0,3,6)):
        at=p+along*f
        spans=[]
        for m in net.matches(at,z,16,.45):
            lane=net.lanes[m.lane]
            poly=lane.polygon
            if (lane.group!=target.group or lane.flags&(32|512) or
                    not poly or abs((lane.at(m.station)[2]/f).real)<.93):
                continue
            # Intersect the actual lane outline with the transverse line.
            # Concave outlines can contribute multiple disjoint spans.
            hits=[]
            a=(complex(*poly[-1])-at)/f
            for v in poly:
                b=(complex(*v)-at)/f
                if (a.real<0)!=(b.real<0):
                    hits.append(a.imag-a.real*(b-a).imag/(b-a).real)
                a=b
            hits.sort()
            spans.extend((lo,hi,lane.id) for lo,hi in zip(hits[::2],hits[1::2]))
        connected=set()
        right=left=0.
        for lo,hi,i in sorted(spans):
            if not connected or lo>left+.1:
                connected=set()
                right,left=lo,hi
            left=max(hi,left)
            connected.add(i)
            if (right<=0<=left and target.id in connected and road.ids[-1] in connected
                    and left-right>=(7.5 if bike else 11.)):
                break
        else:
            return False
    return True
