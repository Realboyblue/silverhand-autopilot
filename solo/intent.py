"""Free roam selects a new directed leg only when the car is parked."""
from dataclasses import replace
from cmath import phase


def tour(net,s,visited=()):
    here=complex(s.x,s.y)
    matches=net.matches(here,s.z-.42,4,1.25,complex(s.fx,s.fy))
    if not matches:
        raise ValueError('no touring lane')
    m=matches[0]
    lane,station=net.lanes[m.lane],m.station
    distance=0.
    seen=set()
    choices=[]
    for _ in range(60):
        if lane.id in seen:
            break
        seen.add(lane.id)
        exits=[]
        for end,k,at in net.next.get(lane.id,()):
            dest=net.lanes[k]
            if (end<station or k in seen or k in getattr(net,'tight',()) or
                    dest.flags&(128|512) or (lane.id,end,k,at) in net.shifts):
                continue
            bend=abs(phase(dest.at(dest.length)[2]/lane.at(end)[2]))
            exits.append((int(k in visited),round(bend,1),-end,k,at))
        end=lane.length if not exits else -min(exits)[2]
        if not lane.flags&32 and end-station>40 and distance+end-station>150:
            p,h,_=lane.at(min(end-16,max(station+20,760-distance+station)))
            if abs(p-here)>85:
                choices.append((p,h,lane.id))
                if distance+end-station>760:
                    break
        distance+=end-station
        if not exits:
            break
        *_,k,station=min(exits)
        lane=net.lanes[k]
    if not choices:
        raise ValueError('no forward tour')
    p,h,lane_id=choices[-1]
    return replace(s,gx=p.real,gy=p.imag,gz=h),lane_id
