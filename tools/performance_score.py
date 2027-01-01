# SPDX-License-Identifier: MIT
"""Score local-frame controls on a flat pad. Can also consume measured telemetry.

Axes are relative to the approach lane. Positive y is left. The supplied yaw
rate is measured, heading is unwrapped and slip is tail-out positive on a left
turn. Only score uninterrupted certified Street intervals. The caller must
discard missing commands, damaged or suspended intervals before scoring.
"""
import math
from dataclasses import dataclass

@dataclass(frozen=True)
class Sample:
    t:float
    x:float
    y:float
    angle:float
    speed:float
    slip:float
    yaw:float
    turn:float
    gas:float
    brake:float
    hand:int
    phase:str

def slides(samples):
    """Contiguous powered body slip. A change of heading alone earns no credit."""
    groups=[]
    for i,r in enumerate(samples):
        sign=1 if r.yaw>0 else -1
        if (r.speed>=2 and r.gas>.05 and not r.hand and r.brake<.05 and
                abs(r.yaw)>.15 and 10<=math.degrees(sign*r.slip)<=60):
            if not groups or groups[-1][1]!=i-1 or groups[-1][2]!=sign:
                groups.append([i,i,sign])
            else:groups[-1][1]=i
    return [(a,b,d,math.degrees(samples[b].angle-samples[a].angle)*d) for a,b,d in groups]

def gates(samples,side):
    """Each lobe needs its own sustained arc before a directed centre crossing."""
    lobe=0
    offsets=[]
    lower=0
    arrivals=slides(samples)
    for i,(a,b) in enumerate(zip(samples,samples[1:])):
        if a.phase!='cross' or a.speed<=2:continue
        sign=side if lobe%2==0 else -side
        tangent=-side*1j if lobe%2==0 else 1.
        u=complex(a.x-2.5,a.y)/tangent
        v=complex(b.x-2.5,b.y)/tangent
        if not (u.real<0<=v.real):continue
        across=abs(u.imag-u.real*(v.imag-u.imag)/(v.real-u.real))
        if across>1.5 or not any(lower<=j<k<=i and d==sign and angle>=120
                                for j,k,d,angle in arrivals):continue
        offsets.append(across)
        lower=i+1
        lobe+=1
    return offsets

def closures(a,arcs,side):
    # Linear interpolation of positions at every full revolution. Measure
    # circle drift over each turn rather than counting a long spiral as a win.
    runs=[]
    for lo,hi,d,angle in arcs:
        if d!=side or angle<360:continue
        last=complex(a[lo].x,a[lo].y)
        target=math.tau
        offsets=[]
        for p,q in zip(a[lo:hi],a[lo+1:hi+1]):
            x=d*(p.angle-a[lo].angle)
            y=d*(q.angle-a[lo].angle)
            if x<target<=y:
                v=(target-x)/(y-x)
                now=complex(p.x+v*(q.x-p.x),p.y+v*(q.y-p.y))
                offsets.append(abs(last-now))
                last=now
                target+=math.tau
        runs.append(offsets)
    return max(runs,key=len,default=[])

def evaluate(kind,a,failure=None,*,side=1,count=3):
    if len(a)<2 or not all(0<b.t-p.t<=.15 for p,b in zip(a,a[1:])) or not all(
            math.isfinite(v) for r in a for v in (r.x,r.y,r.angle,r.speed,r.slip,r.yaw,r.turn,r.gas,r.brake,r.hand)):
        raise ValueError('non-monotonic or incomplete samples')
    end=next((r for r in a if r.phase in ('brake','hold')),a[-1])
    target={'j_turn':180,'doughnut':180,'turn180':180,'intersection':90,'flick':90}.get(kind,0)
    heading=abs(math.remainder(math.degrees(end.angle)-side*target,360))
    max_heading=max(math.degrees(side*r.angle) for r in a)
    arcs=slides(a)
    primary=max([0]+[v for i,j,d,v in arcs if d==side])
    reverse=max([0]+[v for i,j,d,v in arcs if d==-side])
    exitspeed=end.speed
    settled=not failure and a[-1].t-end.t>=.45 and all(r.speed<=.18 for r in a if r.t>=a[-1].t-.4)
    exit_ok=heading<12 and exitspeed>4 and abs(end.slip)<.12
    success=False
    crossings=[]
    loops=[]
    if kind=='eight':
        crossings=gates(a,side)
        success=len(crossings)==count*2
    elif kind=='doughnut':
        loops=closures(a,arcs,side)
        success=len(loops)>=count and max(loops[:count])<=4
    elif kind=='intersection':
        success=max_heading<=120 and abs(end.x-18)<=2 and side*end.y>=7 and primary>=15 and any(r.hand for r in a if r.t<end.t)
    elif kind=='flick':
        success=max_heading<=120 and primary>=15 and min(side*r.angle for r in a)<-.08 and not any(r.hand for r in a if r.t<end.t)
    elif kind=='s_bend':success=primary>=15 and reverse>=15
    elif kind=='turn180':success=abs(side*math.degrees(end.angle)-180)<12
    elif kind=='recover':success=abs(a[0].slip)>.3 and abs(end.y)<2 and end.x>=7
    if kind=='turn180':success=success and max_heading<=210
    lane_error=None
    if kind=='j_turn':
        success=(max_heading<=210 and abs(side*math.degrees(end.angle)-180)<12
                 and min((r.x for r in a if side*r.angle<math.pi/2),default=0)<-3)
    sweep=kind in ('slalom','pace_slalom','drift_slalom')
    if sweep or kind=='avoid':
        stations=[(30+22*i,(-1)**i*side*2) for i in range(6)] if sweep else [(55,side*4),(95,0.)]
        errors=[]
        for station,y in stations:
            for p,q in zip(a,a[1:]):
                if p.x<station<=q.x:
                    u=(station-p.x)/(q.x-p.x)
                    errors.append(abs(y-p.y-u*(q.y-p.y)))
                    break
        if errors:lane_error=round(max(errors),3)
        success=(len(errors)==len(stations) and max(errors)<=1. and exitspeed>10.
                 and max(abs(r.y) for r in a)<=6. and max(abs(r.angle) for r in a)<.95)
        if kind=='avoid':
            # Width of a stationary obstruction plus ego half-width and margin.
            success=success and all(side*r.y>2.6 for r in a if 50<=r.x<=60)

    if kind=='drift_slalom':
        # A heading reversal earns no credit on its own. Require three
        # alternating powered arcs within the six-gate section itself.
        direction=0
        linked=0
        for i,j,d,arc in slides([r for r in a if 18<=r.x<=154]):
            if arc>=10 and direction!=d:
                linked+=1
                direction=d
        success=success and linked>=3 and abs(end.y)<1.5
    if kind=='s_bend':success=success and max_heading<=120
    return dict(lane_error_m=lane_error,max_heading_deg=round(max_heading,2),passed=bool(success and settled and exit_ok),reason=failure or '',
                elapsed_s=round(a[-1].t,3),peak_speed=round(max(r.speed for r in a),3),
                powered_arc_deg=round(primary,2),opposite_arc_deg=round(reverse,2),
                revolutions=len(loops),max_closure_m=round(max(loops),3) if loops else '',
                directed_gates=len(crossings),max_gate_m=round(max(crossings),3) if crossings else '',
                exit_x=round(end.x,3),exit_y=round(end.y,3),exit_mps=round(exitspeed,3),
                heading_error_deg=round(heading,2),exit_slip_deg=round(math.degrees(end.slip),2),
                stop=bool(settled),exit_aligned=bool(exit_ok))
