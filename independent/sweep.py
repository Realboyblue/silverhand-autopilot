"""Continuous conservative overlap, following Bernard's interval review."""
import math


def overlap(p, q, a, b):
    """First fraction in [0,1] where both axes overlap for a chord with expanding bounds."""
    if not all(map(math.isfinite, (*p,*q,*a,*b))) or min(*a,*b)<0:
        raise ValueError("invalid envelope")
    lo, hi = 0., 1.
    for j in (0,1):
        for sign in (-1,1):
            start=sign*p[j]-a[j]
            end=sign*q[j]-b[j]
            if start>0 and end>0:
                return None
            if start>0:
                lo=max(lo,start/(start-end))
            elif end>0:
                hi=min(hi,start/(start-end))
            if lo>hi:
                return None
    return lo


def travel(t,v,decel):
    """Measured speed, a pedal response allowance, then constant braking to rest."""
    if not decel or t<=.42:
        return t*v
    u=min(t-.42,v/decel)
    return .42*v+u*(v-.5*decel*u)


def collision(plan,actor,i,v,duration,lag=.27,tracking=0,decel=0):
    """Project into a nearly straight road frame. Return time of first possible overlap."""
    p,w,l,b,error=actor
    step=.15
    # Quintic lateral chord sag <= a_max*dt^2/8. The same bound covers any
    # acceleration within the envelope on the other body.
    sag=(5.78*abs(plan.shift)*(v/plan.length)**2+2+
         1.875*abs(plan.shift)*decel/plan.length)*step**2/8
    # Stopped vehicles show near-zero velocity residual. Project moving
    # vehicles more conservatively and reassess each fresh snapshot.
    moving=abs(w)>.35
    for n in range(math.ceil(duration/step)+1):
        t=min(duration,n*step)
        distance=travel(t,v,decel)
        station=i+distance
        nominal=plan.offset(station)
        early=plan.offset(station-v*lag)
        late=plan.offset(station+.06*v)
        side=(min(early,nominal,late)+max(early,nominal,late))*.5
        slope=(late-early)/max(.1,v*(lag+.06))
        rotation=abs(math.sin(math.atan(slope)))
        extra=error+(.12*t+.06*t*t if moving else .02*t)
        half=(3+l+extra+rotation+.15*t+decel*step**2/8,
              1.17+b+extra+2.65*rotation+(max(early,nominal,late)-min(early,nominal,late))*.5+sag+
              abs(tracking)*max(0,1-t/.65))
        pos=(p.real+w.real*t-distance,p.imag+w.imag*t-side)
        if n:
            hit=overlap(prev,pos,radius,half)
            if hit is not None:
                return prev_t+(t-prev_t)*hit
        prev,radius,prev_t=pos,half,t
    return None
