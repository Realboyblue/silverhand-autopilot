"""Choose space away from active interceptors, retaining ordinary collision vetoes."""


def interceptors(world,s):
    # Require both a police vehicle and a current chase indication. Never
    # treat ordinary police traffic or unrelated combat as a pursuit.
    return tuple(a for a in world.tracks.values() if getattr(a,'pursuing',False)
                 and 0<=s.t-a.stamp<=.24 and abs(a.height-s.z)<2.2)


def exposure(road,i,curve,s,threats):
    """Bounded tie-breaker on reachable paths. Project only briefly."""
    risk=0.
    for dt in (.55,1.1,1.65,2.2):
        j=min(road.end,i+round((s.planar+min(dt*1.5,3))*dt))
        point=road.p[j]+1j*road.f[j]*curve.offset(j)
        for a in threats:
            distance=abs(point-a.pos-(dt+s.t-a.stamp)*a.velocity)
            risk=max(risk,12-distance)
    return risk*.85


def roadblock(net,pilot,s,threats):
    # At rest, avoid the actual obstructed link when on the same deck.
    # Never infer that an interceptor alongside or behind closes a lane.
    road=pilot.road
    start=pilot.i
    root=road.ids[start]
    for a in threats:
        if abs(a.velocity)>2:
            continue
        for j in range(start+4,min(start+65,road.end+1),2):
            k=road.ids[j]
            if k!=root and abs(road.p[j]-a.pos)<2.6 and abs(road.deck[j]+.42-a.height)<1.8:
                return k


def pulling_away(world,s,threats):
    """A fresh rear chase need not cap an already clear straight at cruise.

    Keep these actors in the ordinary collision and interception sweeps.
    A cut across the car's path, a closing unit or a missing observation
    always loses the exception. No inferred wanted level or escape.
    """
    if not threats or s.speed<20 or not 0<=s.t-world.stamp<=.15:
        return False
    p,f=complex(s.x,s.y),complex(s.fx,s.fy)
    if abs(f)<.98:
        return False
    for a in threats:
        if (not a.police or not a.pursuing or abs(a.turn_rate)>.12
                or a.stamp!=world.stamp or (a.heading/f).real<.96):
            return False
        v=a.velocity/f
        q=(a.pos-p)/f+v*(s.t-a.stamp)
        if (q.real>=-14-a.error or not 2<=v.real<s.speed-1
                or abs(v.imag)>1.5):
            return False
    return True
