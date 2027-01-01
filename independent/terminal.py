"""Rolling, lane-aligned stop evidence. A pin projection is never an arrival."""
from dataclasses import dataclass
from math import cos, sin, hypot, ceil, floor, isfinite
from cmath import phase
from lattice import contact, objects

# Coordinates are longitudinal metres relative to the terminal lane tangent.
FIRST = 22000
STATIONS = range(-8, 9)


def strips(r, batch, count, *, fine=False):
    """Interleave complete sections at .8 m or .4 m within one batch."""
    f = r.f[-1]
    # The observer seeds each vertical ray from the preceding centre.
    # Wrapping from +8 to -8 in one batch loses the surface on grades.
    for index in range(batch,min(len(STATIONS),batch+count)):
        q = r.p[-1]+f*STATIONS[index]
        tag = FIRST+index
        yield tag,q.real,q.imag,f.real,f.imag
        for layer,shift in enumerate((.8,.4,1.2) if fine else (.8,)):
            p=q+shift*1j*f
            yield -tag-1-30000*layer,p.real,p.imag,f.real,f.imag


@dataclass(frozen=True)
class StopSite:
    x: float
    y: float
    miss: float


def support(rows, now, height, grade=0.):
    spans = {}
    for x in STATIONS:
        row = rows.get(x)
        if not row or not 0 <= now-row.stamp <= .72 or len(row.ground) not in (18,36):
            continue
        # The connected component under the terminal traffic lane. A
        # separate raised strip may be pavement even at nearly equal z.
        choices = [(lo,hi) for lo,hi,z in row.intervals(height+grade*x,.45,0) if lo<=0<=hi]
        if len(choices)==1:
            spans[x] = choices[0]
    return spans


def parallel_sections(c,s,proof):
    """Return a STATIONS slice for incomplete footprint or pin evidence."""
    r=c.road
    local=(complex(s.x,s.y)-r.p[-1])/r.f[-1]
    pin=(r.goal-r.p[-1])/r.f[-1]
    angle=phase(complex(s.fx,s.fy)/r.f[-1])
    if abs(angle)>.15:
        return
    # Cover the worst allowed rotation even if the car settles a little.
    half=2.65+1.15*sin(.15)+.1+.04
    start=min(floor(local.real-half),floor(pin.real)-1)
    end=max(ceil(local.real+half),ceil(pin.real)+1)
    if start<STATIONS.start or end>=STATIONS.stop:
        return
    rows=c.terminal
    if not proof['rows'] or any(j not in rows or not 0<=s.t-rows[j].stamp<=.72
                                for j in range(start,end+1)):
        return start-STATIONS.start,end-STATIONS.start+1


def window(spans, x, angle=0.):
    """Conservative envelope of the rotated footprint, including both ends."""
    half = 2.65*abs(cos(angle))+1.15*abs(sin(angle))+.1
    wide = 1.15*abs(cos(angle))+2.65*abs(sin(angle))+.1
    start, end = floor(x-half), ceil(x+half)
    if start < -8 or end > 8:
        return
    lo, hi = -float('inf'),float('inf')
    for j in range(start,end+1):
        if j not in spans:
            return
        a,b = spans[j]
        lo,hi = max(lo,a+wide),min(hi,b-wide)
    if lo<=hi:
        return lo,hi


def nearest(spans, pin):
    """Nearest measured supported site among parallel stops on this approach."""
    sites = []
    for j in range(-20,21):
        x = j/4
        interval = window(spans,x)
        if interval:
            a,b = interval
            y = max(a,min(b,pin.imag))
            sites.append(StopSite(x,y,hypot(x-pin.real,y-pin.imag)))
    return min(sites,key=lambda s:s.miss,default=None)


def approach_offset(c, now):
    """A lateral proposal for the final braking zone, never an arrival."""
    r = c.road
    grade = (r.deck[-1]-r.deck[-7])/6
    spans = support(c.terminal,now,r.deck[-1],grade)
    # Stop control settles short of the final station. Insist that the
    # body fits throughout the final two metres, including beyond the pin.
    early, late = window(spans,-2), window(spans,0)
    if not early or not late:
        return
    low, high = max(-2.,early[0],late[0]), min(2.,early[1],late[1])
    if low<=high:
        return max(low,min(high,((r.goal-r.p[-1])/r.f[-1]).imag))


def measured_support(c,s,local,grade):
    """Anchor to the stopped chassis only with corroborating ground."""
    deck = c.road.deck[-1]
    height = s.z-.42-grade*local.real
    if abs(height-deck)>=1.25:
        return {}
    spans = support(c.terminal,s.t,height,grade)
    for x in {floor(local.real),ceil(local.real)}:
        if x not in spans:
            return {}
        row = c.terminal[x]
        k = round((local.imag+6.4)/(14.4/len(row.ground)))
        if not 0<=k<len(row.ground) or abs(row.ground[k][0]-height-grade*x)>.16:
            return {}
    return spans


def corroborated(c, s, local, grade):
    """Return connected intervals for an already stationary car only."""
    if s.planar>=.14 or s.air or not all(map(isfinite,(grade,s.z,s.t,local.real))):
        return {}
    spans=measured_support(c,s,local,grade)
    if not spans:
        return {}
    h=s.z-.42-grade*local.real
    deck=c.road.deck[-1]

    def centre(row):
        return row.ground[8*len(row.ground)//18][0]

    # A broad lateral band still needs longitudinal agreement. In
    # particular, the generic 45 cm search radius can span a step.
    for j in list(spans):
        if not abs(centre(c.terminal[j])-h-grade*j)<=.16:
            del spans[j]
    if not all(j in spans for j in (floor(local.real),ceil(local.real))):
        return {}

    def strip(j):
        row=c.terminal.get(j)
        if (not row or len(row.ground) not in (18,36)
                or not 0<=s.t-row.stamp<=.72):
            return
        estimated=h+grade*j
        mapped=deck+grade*j
        z=centre(row)
        if not (abs(z-mapped)<=.075 and abs(z-estimated)<=.075):
            return
        choices=[(lo,hi) for lo,hi,_ in row.intervals(estimated,.45,0,mapped)
                 if lo<=0<=hi and hi-lo>=4]
        if len(choices)==1:
            return choices[0]

    for j in range(-7,8):
        if j in spans:
            continue
        band=[strip(k) for k in range(j-1,j+2)]
        if all(band) and min(b[1] for b in band)-max(b[0] for b in band)>=4:
            spans[j]=band[1]
    return spans


def departing_traffic(c,s,p,axis):
    """Only an observed, receding car and its verified passengers can
    clear the 25 m terminal exclusion. Keep the entire close field and
    the independent swept stop check, even for that car.
    """
    w=c.world
    for key,a in w.tracks.items():
        if abs(a.pos-p)>=25:
            continue
        if (not (getattr(a,'ordinary_car',False) or getattr(a,'mounted',False))
                or a.police or key not in w.observed or a.stamp!=w.stamp
                or abs(a.turn_rate)>.15 or a.error>.45
                or ((a.pos-p)/axis).real<17 or (a.velocity/axis).real<5
                or (a.heading/axis).real<.85):
            return False
    return True


def uphill_room(c,s):
    """Measured straight runout for a rolling uphill finish, in metres.

    A lateral pin can leave a short chord of the arrival disk. Confirm the
    actual direction reaches it and survey the complete stopping footprint
    before using any of the lattice's artificial end-of-route reserve.
    """
    r=c.road
    f=r.f[-1]
    p=complex(s.x,s.y)
    axis=complex(s.fx,s.fy)
    axis/=abs(axis)
    local=(p-r.p[-1])/f
    delta=(r.goal-p)/axis
    grade=(r.deck[-1]-r.deck[-7])/6
    direction=axis/f
    angle=abs(phase(direction))
    if (angle>.12 or not -2.15<=local.real<-.35
            or not 4<abs(delta)<=5.1 or not 3.<abs(delta.imag)<3.87
            or not 0<delta.real<=3.3
            or not .12<grade<.26 or abs(s.fz-grade)>.05
            or abs(s.z-.42-grade*local.real-r.deck[-1])>.12
            or not 0<=s.seq-c.world.seq<=5 or not hasattr(c.world,'stamp')
            or not 0<=s.t-c.world.stamp<=.16 or not 0<=s.seq-c.ready<=6
            or c.transient or not departing_traffic(c,s,p,axis)):
        return 0.
    spans=measured_support(c,s,local,grade)
    # +4 is required to spend the extra metre. The +3 stopping survey
    # alone still permits a slower approach up to station zero.
    end=1 if 4 in spans else 0
    room=(end-local.real)/direction.real
    if abs(delta+local.real/direction.real)>3.92:
        return 0.
    # The chassis can be oblique to the final tangent even when it follows
    # the arriving lane. Cover the entire lateral travel, including the
    # turned front and rear corners, across every occupied road section.
    y=local.imag+room*direction.imag
    for x in (local.real,end):
        bound=window(spans,x,angle+.025)
        if (not bound or min(local.imag,y)<bound[0]+.2 or
                max(local.imag,y)>bound[1]-.2):
            return 0.
    if contact(p,p+axis*room,axis,s.z,0,2.5,list(objects(c,s)),2.85,1.5)[0]:
        return 0.
    return room


def stationary_support(proof):
    """A paired lane also needs continuous measured ground through to the pin."""
    return proof['support'] and proof['clear'] and proof.get('same_deck',True)


def evidence(c, s, first, waiting):
    """Called only after measured rest. No approval from a projection alone."""
    r = c.road
    f = r.f[-1]
    pos = complex(s.x,s.y)
    local = (pos-r.p[-1])/f
    pin = (r.goal-r.p[-1])/f
    heading = phase(complex(s.fx,s.fy)/f)
    grade = (r.deck[-1]-r.deck[-7])/6
    # Only a direct parked Full Send car may use a separately measured
    # upper strip. Keep rolling, parallel and access checks independent.
    direct=(getattr(c,'full_send_car',False) and not getattr(r,'stop_bound',None)
            and not getattr(r,'kerb_bound',None) and not getattr(r,'access',False))
    spans = (corroborated if direct else measured_support)(c,s,local,grade)
    site = nearest(spans,pin)
    bounds = window(spans,local.real,heading)
    miss = abs(r.goal-pos)
    clear = (not waiting and 0 <= s.t-c.world.stamp <= .2 and
             not contact(pos,pos,complex(s.fx,s.fy)/abs(complex(s.fx,s.fy)),s.z,
                         0,.55,list(objects(c,s)),2.8,1.25)[0])
    supported = bool(bounds and bounds[0]<=local.imag<=bounds[1])
    aligned = (abs(heading)<=.15 and abs(s.z-first.gz)<=2 and s.planar<.14
               and bool(spans))
    # A finite scan cannot rule out another approach or a different heading.
    # Only emit local evidence. Never turn this into strict arrival credit.
    result = dict(miss=miss, support=supported, clear=clear, aligned=aligned,
                  rows=len(spans), nearest=site and vars(site), local_only=True,
                  deck_error=s.z-.42-r.deck[-1]-grade*local.real)
    if getattr(r,'stop_bound',None):
        inside=abs(local.imag)+2.65*abs(sin(heading))+1.15*abs(cos(heading))<=r.stop_bound+1.25
        joined=all(j in spans and spans[j][0]<=pin.imag<=spans[j][1]
                   for j in range(floor(pin.real)-1,ceil(pin.real)+2))
        # A thin divider can sit between adjacent ground samples. Veto
        # a stop if a measured static hit separates the car and the pin.
        lo,hi=sorted((local.imag,pin.imag))
        wall=any(abs(q.real-pin.real)<2 and lo<=q.imag<=hi
                 for p,_,z in c.hits.values() if abs(z-s.z)<2.8
                 for q in [(p-r.p[-1])/f])
        result['same_deck']=bool(inside and joined and not wall and clear and supported and aligned)
    if (site and len(spans)==len(STATIONS) and abs(pin.real)<1 and
            4.4<site.miss<=8 and 4<miss<=8 and abs(local-complex(site.x,site.y))<=.45
            and supported and clear and aligned):
        result['candidate']='kerbside-review'
    return result
