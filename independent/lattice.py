"""Receding horizon over a connected, observed strip of road. Left positive."""
from dataclasses import dataclass
from cmath import phase
from bisect import bisect_left
from math import atan, cos, sin, sqrt, tan
from corridor import stopping, speed_limit
from path import clamp
from sweep import overlap
from manoeuvres import Response, kerb_speed


def defer_alternatives(s, option, old, lag, brake, power):
    """On a slow game tick, finish a complete sweep of the existing line first."""
    return (old is not None and option.curve is old.curve and .050<=s.dt<.085
            and not s.air and s.planar>=15 and option.reason=='range'
            and not option.curve.rejoin and abs(option.curve.goal)<=2
            and option.cost<float('inf') and option.exposure<.5 and not option.graze_m
            and option.limit>=s.planar
            and option.room>=8+stopping(s.planar,.085,lag,brake,max(16.,power)))


def defer_pass(s, option, old, world, i, road):
    """Recheck the current braking line before spending a slow tick on a pass."""
    if (old is None or old.reason!='body' or option.curve is not old.curve
            or option.reason!='body' or not .060<=s.dt<.085 or s.air
            or s.planar<18 or not 0<s.planar-option.limit<=4
            or s.brake<=.05 or s.gas or option.room<2*s.planar
            or not option.cost<float('inf') or option.exposure or option.graze_m
            or option.curve.rejoin or abs(option.curve.goal)>1.65
            or abs(option.curve.offset(i)-option.curve.goal)>.25
            or abs(option.curve.angle(i))>.015 or road.end-i<100
            or max(map(abs,road.k[i:i+45]))>.004 or len(world.tracks)!=1
            or not 0<=s.t-world.stamp<=.15 or not 0<=s.seq-world.seq<=4):
        return False
    key,a=next(iter(world.tracks.items()))
    q=(a.pos-complex(s.x,s.y))/road.f[i]
    return (key in world.observed and a.stamp==world.stamp and a.ordinary_car
            and not (a.pedestrian or a.police or a.pursuing)
            and (a.heading/road.f[i]).real>.94 and abs(a.velocity)<2
            and abs(q.imag)<3 and q.real>2*s.planar)


def reverse_pose(p,f,distance,k):
    if not k:
        return p-f*distance,f
    a=-distance*k
    return p+f*complex(sin(a),1-cos(a))/k,f*complex(cos(a),sin(a))


@dataclass(frozen=True)
class Curve:
    start: float
    initial: float
    slope: float
    goal: float
    length: float
    delay: float
    merge: float = float("inf")
    rejoin: float = 0.

    def offset(self,j):
        x=j-self.start
        if x<=self.delay:
            return self.initial+x*self.slope
        u=(x-self.delay)/self.length
        if u>=1:
            if j<=self.merge:
                return self.goal
            a=min(1.,(j-self.merge)/self.rejoin)
            return self.goal*(1-a**3*(10+a*(6*a-15)))
        y=self.initial+self.delay*self.slope
        # Quintic Hermite, zero final slope and zero end curvatures.
        return (y+(self.goal-y)*u**3*(10+u*(6*u-15))+
                self.slope*self.length*u*(1-u)**3*(1+3*u))

    def angle(self,j):
        return atan((self.offset(j+1)-self.offset(j-1))*.5)

    def parking_line(self,start,end,site,bound):
        """Keep the complete car on its own side while following a lead."""
        if not bound or self.goal!=site or self.rejoin:
            return False
        for j in range(start,end+1):
            angle=self.angle(j)
            half=1.15*abs(cos(angle))+2.65*abs(sin(angle))
            if abs(self.offset(j))+half>bound+1.25:
                return False
        return True


class Centerline(Curve):
    """A measured pass between two traffic rows, not a corner apex."""


@dataclass
class Option:
    curve: Curve
    room: float
    limit: float
    cost: float
    reason: str
    age: float
    width: float
    exposure: float = 0
    graze_m: float = 0.


def sprint_cost(progress,room,limit,effort,exposure,offset,switch,clearance,
                age,reason,shortcut,graze):
    """Equivalent metres lost against a clear line over the next few seconds.

    Reward station gain, not kilometres driven. A line to the same station
    via a shorter chord saves time. A known dead end loses the speed needed
    to restart. Comfort buys tie breaks, not a stationary wait.
    """
    restart=max(0.,12.-room) if reason in ('body','bend','edge','turn') else 0.
    return (-progress-1.35*limit-.9*shortcut+1.6*restart+
            .14*abs(offset)+.26*switch+.38*effort+.22*exposure+
            .42*clearance+age+(2.+9.*graze if graze else 0.))


@dataclass
class Body:
    pos: complex
    v: complex
    axis: complex
    z: float
    length: float
    width: float
    error: float
    growth: float
    parked_civilian: bool = False
    ordinary_car: bool = False
    identity: object = None
    turn_rate: float = 0.


def objects(c,s):
    for key,a in c.world.tracks.items():
        age=s.t-a.stamp
        axis=a.heading/abs(a.heading) if abs(a.heading)>.5 else 1
        l,w=(.44,.44) if a.pedestrian else (2.75,1.16)
        yield Body(a.pos+age*a.velocity,a.velocity,axis,a.height,l,w,
                   min(1,a.error)+age*1.5,.48 if a.pedestrian else (.20 if abs(a.velocity)>.4 else .01),
                   not a.velocity and not a.pedestrian and not a.police and a.still_s>=2.2 and
                   .9<abs(a.heading)<1.1 and 0<=age<=.02 and key in c.world.observed,
                   getattr(a,'ordinary_car',False) and not a.police and not a.pedestrian
                   and not getattr(a,'pursuing',False)
                   and 0<=age<=.13 and key in c.world.observed and a.error<=.18
                   and abs(a.turn_rate)<.045 and .95<abs(a.heading)<1.05,
                   key,getattr(a,'turn_rate',0.))
    for q,stamp,z in c.hits.values():
        yield Body(q,0,1,z,.19,.19,.08,0)
    for q,size in c.transient:
        yield Body(q,0,1,s.z,size,size,.14,.55)


def crossing_room(q,v,rate):
    """Yield to a measured turn across the lane before a linear sweep intersects."""
    if not (2<q.real<72 and 1.5<abs(q.imag)<10 and v.real< -1.5 and
            2<abs(v)<13 and .08<abs(rate)<1.45 and q.imag*rate>0):
        return
    # Constant turn-rate projection out to the crossing. Stop integrating
    # rotation at a perpendicular heading. A U-turn is not assumed.
    if q.imag*v.imag>abs(q.imag)*.4:
        return
    front=float('inf')
    step=.2
    rot=complex(cos(rate*step),sin(rate*step))
    for _ in range(16):
        w=v*rot if v.real<0 else v
        q+=(v+w)*(.5*step)
        v=w
        if abs(q.imag)<3.5:
            front=min(front,q.real)
    if front<float('inf'):
        return max(0.,front-6.1)


def closing_limit(s,tracks,brake,power,lag):
    """Limit closing speed until measured flank clearance, even on a new curve."""
    p=complex(s.x,s.y)
    f=complex(s.fx,s.fy)
    limit=float('inf')
    flank=[]
    for actor in tracks:
        if actor.pedestrian or abs(actor.height-s.z)>2.8:
            continue
        dt=s.t-actor.stamp
        v=actor.velocity/f
        q=(actor.pos-p)/f+dt*v
        if (actor.heading/f).real<.72:
            # A slow oncoming vehicle can start a turn inside our full
            # braking distance. Reserve response time before it rotates.
            if (4<q.real<62 and abs(q.imag)<6.3 and -9<v.real< -3 and
                    (actor.heading/f).real<-.88 and q.imag*v.imag<4):
                limit=min(limit,max(9.,speed_limit(q.real-17,dt,brake,power,lag)))
            room=crossing_room(q,v,getattr(actor,'turn_rate',0.))
            if room is not None:
                limit=min(limit,speed_limit(room,dt,brake,power,lag))
            continue
        if (0<=dt<.22 and 2.5<q.real<47 and 2.6<abs(q.imag)<5.6
                and -.35<=v.real<7 and (actor.heading/f).real>.85):
            flank.append((q,v,dt))
        if not (1<v.real and 2.5<q.real<38):
            continue
        # Constant velocity extrapolation can briefly open the planned
        # lane on a bend while the actual bumpers still overlap laterally.
        # Only give the lead credit for its emergency stopping distance.
        width=2.85+min(.45,actor.error+dt)
        if abs(q.imag)>width and abs(q.imag+lag*v.imag)>width:
            continue
        room=q.real-5.7-actor.error+v.real**2/18
        limit=min(limit,speed_limit(room,dt,brake,power,lag))
    # A slow car beside a stopped queue can pull out before its nose
    # crosses the lane line. Reserve stopping room while passing the
    # tail. A measured inward cut removes the rolling allowance.
    for q,v,age in flank:
        if q.real>28 or not any(5<(b-q).real<19 and abs((b-q).imag)<1.8
                                and abs(u)<.6 for b,u,_ in flank):
            continue
        cap=speed_limit(q.real-6,age,brake,power,lag)
        inward=q.imag*v.imag<-.35*abs(q.imag)
        limit=min(limit,cap if inward else max(10.,cap))
    return limit


class StaticStrip:
    """Index repeated fixed ray hits along a single road bin."""
    def __init__(self,axis,points,other):
        self.axis=axis
        self.other=other
        self.points=sorted(points,key=lambda b:(b.pos/axis).real)
        self.stations=[(b.pos/axis).real for b in self.points]

    def sweep(self,p,q,f,z,half,wide):
        # Same fixed .19 m square and .08 m uncertainty as objects().
        # Include the full 8 m clearance cost band, not just the body.
        h=1/f
        rx=half+.19*abs(h.real)+.19*abs(h.imag)+.08
        ry=wide+.19*abs(h.real)+.19*abs(h.imag)+.08
        a,b=(p/self.axis).real,(q/self.axis).real
        rot=f/self.axis
        reach=rx*abs(rot.real)+(ry+8+abs(((q-p)/f).imag))*abs(rot.imag)+1e-6
        lo=bisect_left(self.stations,min(a,b)-reach)
        hi=bisect_left(self.stations,max(a,b)+reach)
        closest=8.
        radius=14+abs(q-p)
        for obj in self.points[lo:hi]:
            delta=obj.pos-p
            if abs(z-obj.z)>2.8 or abs(delta)>radius:
                continue
            start,end=delta/f,(obj.pos-q)/f
            if (start.real>rx and end.real>rx) or (start.real<-rx and end.real<-rx):
                continue
            gap=abs(end.imag)-ry
            if gap<closest:
                closest=max(0.,gap)
            if (start.imag>ry and end.imag>ry) or (start.imag<-ry and end.imag<-ry):
                continue
            box=rx,ry
            if overlap((start.real,start.imag),(end.real,end.imag),box,box) is not None:
                return True,0.
        return False,closest


def contact(p,q,f,z,t0,t1,bodies,half,wide,*,creep=False,brush=False,graze=False):
    """A negative clearance records the deepest permitted side overlap.

    Pass a fresh set per candidate to limit this to one car on one side
    across the full sweep. Never consume that allowance on a rejected chord.
    """
    closest=8.
    pending=None
    if isinstance(bodies,StaticStrip):
        hit,closest=bodies.sweep(p,q,f,z,half,wide)
        if hit:
            return True,0.
        bodies=bodies.other
    for b in bodies:
        if abs(z-b.z)>2.8 or abs(b.pos+b.v*t0-p)>14+abs(b.v)*(t1-t0)+abs(q-p):
            continue
        h=b.axis/f
        dx,dy=abs(h.real),abs(h.imag)
        pad=b.error+b.growth*min(t1,3)
        rx=half+b.length*dx+b.width*dy+pad
        ry=wide+b.width*dx+b.length*dy+pad
        a=(b.pos+b.v*t0-p)/f
        d=(b.pos+b.v*t1-q)/f
        if min(a.real,d.real)>rx or max(a.real,d.real)<-rx:
            continue
        comfort=.09 if creep and leaving_flank(a,d,h,b) else 0.
        # Only an identified parallel car may be displaced sideways.
        # Keep longitudinal, yaw, uncertainty and fixed-object margins.
        # An overlap through the nose or a crossing is still a hard veto.
        if (brush and (brush is True or brush==(b.identity,))
                and b.ordinary_car and h.real>.997 and abs((b.v/f).imag)<.25
                and min(abs(a.imag),abs(d.imag))>=2.04 and a.imag*d.imag>0
                and abs(d.imag)>=abs(a.imag)-.12):
            comfort=.39
        ry-=comfort
        closest=min(closest,max(abs(d.imag)-ry,0))
        if min(a.imag,d.imag)>ry or max(a.imag,d.imag)<-ry:
            continue
        # Complete the separating-axis test. A car angled behind us can
        # overlap both projections in our frame and still be separated by
        # its own side plane for the entire motion. Never skip a crossing.
        if b.length>.5 and dy>.001:
            u,w=a/h,d/h
            bx=b.length+half*dx+wide*dy+pad
            by=b.width+(wide-comfort)*dx+half*dy+pad
            if (min(u.real,w.real)>bx or max(u.real,w.real)<-bx or
                    min(u.imag,w.imag)>by or max(u.imag,w.imag)<-by):
                continue
        box=(rx,ry)
        entry=overlap((a.real,a.imag),(d.real,d.imag),box,box)
        if entry is not None:
            if ((graze is not True and not isinstance(graze,set)) or
                    brush or creep or not b.ordinary_car):
                return True,0.
            key=(b.identity if b.identity is not None else id(b),a.imag>0)
            prior=isinstance(graze,set) and key in graze
            if ((pending is not None and pending!=key) or
                    isinstance(graze,set) and graze and not prior):
                return True,0.
            depth=side_graze(a,d,h,b,z,half,wide,pad,t0,t1,entry,prior)
            if depth is None:
                return True,0.
            closest=min(closest,-depth)
            pending=key
    if pending is not None and isinstance(graze,set):
        graze.add(pending)
    return False,closest


def side_graze(a,d,h,b,z,half,wide,pad,t0,t1,entry,prior):
    """Bound relative speed and intrusion in both cars' body frames."""
    if not (0<=t0<t1 and .997<h.real<=1.00001 and abs(h.imag)<.075 and
            abs(z-b.z)<.5 and 0<=b.error<=.18 and 0<=pad<=.22 and
            0<=b.growth<=.20 and abs(b.turn_rate)<.045 and
            b.length==2.75 and b.width==1.16 and half>=2.65 and wide>=1.15):
        return
    velocity=b.v/b.axis
    if velocity.real<0 or abs(velocity.imag)>.35:
        return
    dt=t1-t0
    rel=(d-a)/dt
    # The extra width above the straight chord includes ego corner
    # swing and sag. Charge that rotation and the observed actor turn.
    normal=max(abs(rel.imag),abs((rel/h).imag))
    swing=2*max(0.,wide-1.25)/dt+abs(b.turn_rate)*(b.length+b.width)
    if not (abs(rel)<=8. and normal+swing<=1.5 and
            normal<=min(abs(rel.real),abs((rel/h).real))):
        return
    u,w=a/h,d/h
    if a.imag*d.imag<=0 or u.imag*w.imag<=0 or a.imag*u.imag<=0:
        return
    # Require side overlap at first touch, never entering via either
    # bumper. Already accepted contacts may slide off the trailing end.
    at=a+(d-a)*entry
    if max(abs(at.real),abs((at/h).real))>4.2 and not (
            prior and a.real*rel.real>0 and u.real*(rel/h).real>0 and
            abs(d.imag)>=abs(a.imag) and abs(w.imag)>=abs(u.imag)):
        return
    dy=abs(h.imag)
    depth=max(wide+b.width*h.real+b.length*dy+pad-min(abs(a.imag),abs(d.imag)),
              b.width+wide*h.real+half*dy+pad-min(abs(u.imag),abs(w.imag)))
    if depth<=.40:
        return max(.001,depth)


def leaving_flank(a,d,h,b):
    """Only spend discretionary padding next to a parked rear quarter."""
    return (b.parked_civilian and not b.v and b.growth<=.01
            and b.error<=.03 and h.real>=.96 and a.real<-3.5 and d.real<a.real
            and abs(a.imag)>2.45 and abs(d.imag-a.imag)<.035*(a.real-d.real))


def nearby(road,i,end,bodies):
    """Broad phase once per 6 m bin, shared by all curves and flight times."""
    cells={}
    fixed=[b for b in bodies if not b.v and b.axis==1 and b.length==b.width==.19
           and b.error==.08 and not b.growth]
    if len(fixed)>=16:
        ids={id(b) for b in fixed}
        bodies=[b for b in bodies if id(b) not in ids]
    else:
        fixed=[]
    for j in range(i,end+1,6):
        center=road.p[min(j+3,end)]
        bucket=[]
        for b in bodies:
            # No upper bound on arrival time. Distance to the actor's
            # whole future ray includes late crossings and stopped targets.
            q=b.pos-center
            if b.v:
                q+=b.v*max(0,-(q.conjugate()*b.v).real/abs(b.v)**2)
            if abs(q)<20:
                bucket.append(b)
        if fixed:
            points=[b for b in fixed if abs(b.pos-center)<20]
            if len(points)>=12:
                bucket=StaticStrip(road.f[min(j+3,end)],points,bucket)
            else:
                bucket.extend(points)
        cells[(j-i)//6]=bucket
    return cells


class Planner:
    def __init__(self,c,cruise):
        self.c=c
        self.cruise=cruise
        self.open_speed=cruise
        self.full_send=False
        self.best=None
        self.waiting={}
        self.reservations={}
        self.outer_tracks={}
        self.merge_intent=None
        self.cleared=set()
        self.diverging={}
        self.departed=set()
        self.passed=set()
        self.failed=[]
        self.attempts=[]
        self.high=0
        self.retries=0
        self.swaps=[]
        self.stable=None
        self.half=2.65
        self.wide=1.15
        self.brake=6.
        self.max_curvature=.13
        self.response=Response()
        self.lateral=6.6
        self.street_turn=None
        self.race=False
        self.tight_approach=False
        self.threats=()
        self.power=5.
        self.lag=.27
        # Unprofiled drivers retain the original discretionary preferences.
        self.corner_entry=1.
        self.brake_preview=.30
        self.pass_cost=.65
        self.commitment=.24
        self.clearance=1.1
        self.civilian_weight=1.
        self.resume_pass=None
        self.resume_behind=frozenset()
        self.resume_floor={}
        self.flank_side=0
        self.outbound=set()
        self.squeeze_start=None

    @property
    def sprint_car(self):
        return self.full_send and self.wide>=1 and getattr(self.c,'full_send_car',False)

    @property
    def race_car(self):
        return self.race and self.wide>=1

    def stopping_offsets(self,bands,half_width):
        """Interior offsets where the road, pin disk and arrival gate overlap."""
        r=self.c.road
        if r.end!=self.c.end or not bands or bands[-1][0]!=r.end:
            return []
        result=[]
        for j,intervals,age in reversed(bands):
            if j<r.end-4:
                break
            delta=(r.goal-r.p[j])/r.f[j]
            if abs(delta.real)>=4:
                continue
            radius=sqrt(16-delta.real**2)
            for left,right,_ in intervals:
                lo=max(-2.,left+half_width,delta.imag-radius)
                hi=min(2.,right-half_width,delta.imag+radius)
                if lo<=hi and not lo<=0<=hi:
                    mid=(lo+hi)*.5
                    if all(abs(mid-x)>.25 for x in result):
                        result.append(mid)
        return result[:2]

    def targets(self,i,e,heading,s,yaw,extra=()):
        v=s.planar
        old=self.best.curve if self.best else None
        if self.waiting and old and (abs(old.offset(i)-e)>=1.05 or abs(old.angle(i)-heading)>=.23):
            goals_to_hold=[old.goal]
        else:
            goals_to_hold=[]
        if (old and abs(old.offset(i)-e)<1.05 and abs(old.angle(i)-heading)<.23
                and not (self.waiting and old.rejoin)
                and (self.waiting or not isinstance(old,Centerline))):
            yield old
        if self.waiting and isinstance(old,Centerline):
            # Never widen into the other row while passing. Refit the
            # same line from the current pose if tracking has drifted.
            delay=v*self.lag
            drift=tan(clamp(heading+.5*self.lag*(yaw-v*self.c.road.k[i]),-.45,.45))
            yield Centerline(i,e,drift,old.goal,max(14,1.4*v),delay)
            return
        lead=v*self.lag
        # At a tight apex the front wheels may already be turning the
        # velocity vector faster than the nose. Also sweep a recovery
        # starting along that measured tangent, before requesting reverse.
        if (self.race_car and not self.waiting and not self.flank_side
                and not self.threats and 3<v<11 and abs(heading)<.4
                and abs(self.c.road.k[i])>.05 and yaw*self.c.road.k[i]>0
                and hasattr(s,'vx')):
            velocity=complex(s.vx,s.vy)/self.c.road.f[i]
            angle=phase(velocity)
            if (angle*heading>0 and abs(angle)<abs(heading)
                    and .05<abs(angle-heading)<.16):
                for length,delay in ((11.,lead),(13.,.5*lead),(9.,lead)):
                    yield Curve(i,e,velocity.imag/velocity.real,0.,length,delay)
        drift=tan(clamp(heading+.5*self.lag*(yaw-v*self.c.road.k[i]),-.45,.45))
        apex=self.apex_line(i,e,drift,lead,v,s.t)
        if apex:
            yield apex
        goals=[0.,-1.6,1.6,-3.65,3.65,-4.65,4.65]
        if self.flank_side:
            # A resumed pass has no old trajectory. Allow a fresh tuck
            # on the same side as the road narrows, never a blind merge.
            goals=[self.flank_side*y for y in (3.65,3.1,2.65,4.65)]
            goals_to_hold=[]
            extra=()
        for y in extra:
            if all(abs(y-g)>.05 for g in goals):
                goals.append(y)
        if abs(e)>.4 and all(abs(e-g)>.45 for g in goals):
            goals.append(e)
        # Do not change the timing of a paired stop or an existing
        # reservation. A fresh lane change needs space for the return
        # and a delayed stop, with no car already running alongside.
        fit=(self.sprint_car and v>=8 and not self.threats and
             not (self.waiting or self.reservations or self.merge_intent or self.resume_pass) and
             (self.c.world.tracks or self.c.hits) and not self.c.parking and
             self.c.end-i>max(80,3*v+stopping(v,0,self.lag,self.brake,self.power)) and
             all(abs(a.pos-complex(s.x,s.y))>10 for a in self.c.world.tracks.values()))
        for goal in goals_to_hold or goals:
            if self.flank_side and goal*self.flank_side<2.6:
                continue
            if self.waiting and old and not self.flank_side and (
                    old.goal*goal<0 or abs(goal)<min(3.5,abs(old.goal))):
                continue
            delta=abs(goal-e-lead*drift)
            length=max(11,1.12*v,sqrt(5.78*delta/.108),max(8,v)*sqrt(5.78*delta/6.4))
            # Keep the previously swept line first. Offer a transition
            # sized for the measured car when joining a flank or escaping
            # a blockage. All choices still go through assess().
            if fit and delta>1:
                fitted=self.response.shift(v,delta,drift,self.lateral)
                if fitted and length*1.04<fitted<length*1.40:
                    yield Curve(i,e,drift,goal,fitted,lead)
            yield Curve(i,e,drift,goal,length,lead)
            if delta>1 and abs(goal)<=3.7:
                yield Curve(i,e,drift,goal,length*1.45,lead)

    def apex_line(self,i,e,drift,lead,v,now):
        """Apex and return as one swept path for a continuous open bend."""
        r=self.c.road
        if (not self.race_car or v<8 or abs(e)>1.15 or
                abs(drift)>.12 or self.waiting or self.flank_side or self.threats or self.c.end-i<80):
            return
        section=r.k[i+12:i+54]
        slide=getattr(self,'slide_controller',None)
        if slide and (
                slide.released is None or now-slide.released<.8):
            # A sustained handbrake candidate needs the ordinary entry
            # and recovery corridor. Keep the grip cut for gentler arcs.
            if slide.began is not None or max(map(abs,r.k[i:i+54]))>=.014:
                return
        bend=sum(section)
        if not .21<abs(bend)<1.45:
            return
        sign=1 if bend>0 else -1
        if min(sign*k for k in section)<-.003 or max(map(abs,section))>.045:
            return
        # Place the end of the transition close to the centre of rotation.
        # The recovery arc must fit inside the ordinary measured corridor.
        peak=sum((j+12)*k for j,k in enumerate(section))/bend
        goal=sign*(2.70 if self.full_send else 1.95)
        length=max(18.,peak-lead,v*sqrt(5.78*abs(goal-e-lead*drift)/self.lateral))
        back=max(19.,v*sqrt(5.78*abs(goal)/self.lateral))
        if (length+lead+back>78 or getattr(r,'junction',None)
                and r.junction[i]<length+lead+back+self.half):
            return
        return Curve(i,e,drift,goal,length,lead,i+length+lead,back)

    def realign(self,s,i,e,heading,bands,bodies):
        """A short heading correction at rest can keep the tail inside a bend."""
        if (s.planar>=.14 or self.waiting or self.threats or abs(e)>.85 or
                not .025<abs(heading)<.18 or bands[-1][0]-i<12):
            return
        r=self.c.road
        slope=tan(heading)
        for length in (6,7,5):
            # Finish near the current offset. Pulling all the way to
            # the centre can sweep the rear onto a kerb on the first metre.
            goal=e+.75*slope
            curve=Curve(i,e,slope,goal,length,0)
            peak=0.
            for step in range(length*4+1):
                j=i+step*.25
                k=r.k[round(j)]
                y=curve.offset(j)
                bend=(curve.offset(j+.25)+curve.offset(j-.25)-2*y)*16
                peak=max(peak,abs((k+bend)/max(.5,1-k*y)))
            if peak>self.max_curvature:
                continue
            option=self.assess(s,i,e,curve,bands,bodies)
            if option.room>=9:
                option.limit=min(option.limit,4.)
                yield option

    def queued_flanks(self,s,i,e):
        """Do not begin a pass into a queue alongside the current lead."""
        if self.waiting or abs(e)>1.25:
            return set()
        road=self.c.road
        f=road.f[i]
        closest={}
        occupied=set()
        for a in self.c.world.tracks.values():
            if a.pedestrian or abs(a.height-s.z)>2 or (a.heading/f).real<.85:
                continue
            q=(a.pos-road.p[i])/f
            # Before committing, require real longitudinal separation
            # from a moving neighbour. Planned acceleration can vanish
            # while braking for the slower car we intend to pass.
            speed=(a.velocity/f).real
            if (2.4<=abs(q.imag)<=6.8 and speed>2. and
                    -6.5-a.error<=q.real<=5.5+a.error):
                occupied.add(1 if q.imag>0 else -1)
            if not 0<q.real<65 or abs(q.imag)>6.8:
                continue
            side=0 if abs(q.imag)<2.4 else (1 if q.imag>0 else -1)
            if side not in closest or q.real<closest[side][0]:
                closest[side]=(q.real,speed)
        if 0 not in closest:
            return set()
        distance,speed=closest[0]
        if self.sprint_car:
            # A distant queue may still leave a supported line between
            # columns or outside them. Test occupancy along each sweep.
            return occupied
        return occupied | {side for side,(x,u) in closest.items() if side and
                x<=distance+10 and u<=speed+1.5 and x+2*u<=distance+2*speed+11}

    def merging_limit(self,s,i):
        """Keep a gap when a turn crosses the tangent of a slower adjacent car."""
        r=self.c.road
        if (not hasattr(r,'junction') or r.junction[i]>40 or
                self.waiting or i+8>=self.c.end):
            return float('inf')
        limit=float('inf')
        for a in self.c.world.tracks.values():
            if a.pedestrian or abs(a.pos-r.p[i])>36 or abs(a.velocity)<1.5:
                continue
            j=min(range(i,min(i+37,self.c.end)+1),key=lambda k:abs(r.p[k]-a.pos))
            lateral=(a.pos-r.p[j])/r.f[j]
            height=r.deck[j]+.42 if hasattr(r,'deck') else s.z
            u=a.velocity/r.f[j]
            if (not 2.5<abs(lateral.imag)<6.6 or abs(lateral.real)>1.5 or
                    abs(a.height-height)>2 or u.real<1.5 or abs(u.imag)>1.4 or
                    (a.heading/r.f[j]).real<.88):
                continue
            # A constant-speed rollout can make a pass appear clear
            # because it predicts accelerating past the adjacent lead.
            # Check geometry independently of that optimistic timing.
            for k in range(j+5,min(j+24,self.c.end)+1,2):
                q=(r.p[k]-a.pos)/a.heading
                if (q.real>0 and abs(q.imag)<2.8 and
                        (r.f[k]/r.f[j]).imag*lateral.imag>1.):
                    gap=j-i+lateral.real-6.5-a.error+u.real**2/18
                    limit=min(limit,max(u.real*.8,speed_limit(
                        gap,max(0,s.t-a.stamp),self.brake,self.power,self.lag)))
                    break
        return limit

    def paired_yield(self,s,i,e):
        """Make room behind a moving neighbour before a paired stop."""
        c=self.c
        r,w=c.road,c.world
        left=c.end-i
        if (not self.sprint_car or self.threats or self.merge_intent or self.resume_pass
                or len(self.waiting)>1 or c.end!=r.end or not getattr(r,'stop_bound',None)
                or not 14<left<=120 or not w.tracks or not 0<=s.t-w.stamp<=.18
                or s.air or s.planar<1):
            return float('inf')
        pin=(r.goal-r.p[-1])/r.f[-1]
        side=1 if pin.imag>0 else -1
        site=side*(r.stop_bound-.10)
        f=r.f[i]
        if ((site-e)*side<2.8 or abs(e-pin.imag)<=4
                or max(map(abs,r.k[i:i+16]))>.015 or (complex(s.fx,s.fy)/f).real<.985):
            return float('inf')
        p=complex(s.x,s.y)
        limit=float('inf')
        for key,a in w.tracks.items():
            if (key not in w.observed or a.stamp!=w.stamp or a.police or a.pedestrian
                    or not a.ordinary_car or abs(a.height-s.z)>1.5
                    or abs(a.turn_rate)>.15 or (a.heading/f).real<.96):
                continue
            u=a.velocity/f
            q=(a.pos+(s.t-w.stamp)*a.velocity-p)/f
            held=key in self.waiting
            # If a second car is catching us in the target corridor,
            # finish letting it through before accelerating for the slot.
            # Only count a closure within the remaining merge approach.
            closing=u.real-s.planar
            catch=(not self.waiting and closing>2 and -25<q.real<0
                   and -q.real/closing<min(4.,(left+pin.real-30)/s.planar))
            if ((self.waiting and not held) or u.real<8 or s.planar-u.real>6
                    or abs(u.imag)>1 or abs(e+q.imag-site)>1.25
                    or not 2.6<q.imag*side<5.6
                    or not (catch or -8-a.error<q.real<(32 if held else 14))):
                continue
            # Don't brake into a follower. In the final positioning zone
            # don't start yielding into a closing slot in the next lane
            # either. An already slow, reserved pass can wait for both.
            for other,b in w.tracks.items():
                if other==key or b.pedestrian or abs(b.height-s.z)>2:
                    continue
                rear=(b.pos+(s.t-b.stamp)*b.velocity-p)/f
                v=(b.velocity/f).real
                if (-max(9.,4*v)<rear.real<=0 and -2.5<side*rear.imag<side*q.imag+2.5
                        and (abs(rear.imag)<2.5 or left+pin.real<=90 and (s.planar>12 or not held))):
                    return float('inf')
            # A reserved pass needs a full delayed stop gap before the
            # normal return sweep can release it. Preserve 30 m for the
            # lateral move and allow six seconds for that gap to open.
            pace=clamp((left-30)/6,5.,10.) if held else 10.
            limit=min(limit,pace,.5*u.real)
        return limit

    def finish_behind(self,s,i,e):
        # The lead can catch us again while we brake at the destination.
        # Estimate time to stop including a full brake ramp, a lateral
        # transition and the longitudinal space needed to get clear.
        left=self.c.end-i
        if not 0<left<=180:
            return False
        road=self.c.road
        f=road.f[i]
        for a in self.c.world.tracks.values():
            if a.pedestrian:
                continue
            q=(a.pos-road.p[i])/f
            v=a.velocity/f
            if not (0<q.real<50 and abs(q.imag)<2.4 and v.real>1 and abs(v.imag)<2
                    and abs(a.height-s.z)<=2.8 and (a.heading/f).real>=.85):
                # Through a bend the lead can lie outside the current
                # tangent even while it follows the terminal lane. Use
                # the same destination reference all the way to the pin.
                if abs(q)>90 or abs(a.velocity)<1:
                    continue
                j=min(range(i,min(self.c.end,i+90)+1),key=lambda j:abs(a.pos-road.p[j]))
                g=road.f[j]
                delta=(a.pos-road.p[j])/g
                v=a.velocity/g
                z=road.deck[j]+.42 if hasattr(road,'deck') else s.z
                if (abs(delta)>2.4 or abs(a.height-z)>2.8 or (a.heading/g).real<.85
                        or v.real<=1 or abs(v.imag)>=2 or j-i+delta.real<=0):
                    continue
                q=j-i+delta
            peak=min(self.cruise,sqrt((2*self.power*left+s.planar**2)/(1+self.power/self.brake)))
            t=left/peak+peak/(2*self.brake)+max(0,peak-s.planar)**2/(2*self.power*peak)
            # Keep room to brake at the original pin. Full Send can
            # finish ahead of a slower lead with a shorter rear buffer.
            buffer=1.0 if self.sprint_car else 1.8
            if q.real+v.real*(t+buffer)+9>=left:
                return True
            # A moving column on both sides can cap our actual passing
            # speed far below the free-road peak. Include the time to gain
            # the rear clearance and fit a complete return before braking.
            speeds={}
            for other in self.c.world.tracks.values():
                b=(other.pos-road.p[i])/f
                u=other.velocity/f
                if (other.pedestrian or abs(other.height-s.z)>2.5 or
                        not 2.4<abs(b.imag)<6.6 or not -22<b.real<q.real+20
                        or abs(u.imag)>2.5 or (other.heading/f).real<.8):
                    continue
                side=1 if b.imag>0 else -1
                speeds[side]=min(speeds.get(side,peak),max(0,u.real))
            if len(speeds)==2:
                options=[]
                for top in speeds.values():
                    gain=top-v.real
                    if gain<=0:
                        continue
                    # Integrate the initial acceleration deficit, then
                    # reserve distinct space for the merge and stopping.
                    deficit=max(0,top-s.planar)**2/(2*self.power)
                    passing=(q.real+10+deficit)*top/gain-deficit
                    options.append(passing+max(23,top*2.1)+top**2/(2*self.brake)+top*self.lag)
                if not options or min(options)>=left:
                    return True
        return False

    def pulling_away(self,s,i,a,q):
        """Confirm departure on a curve from rest using the lead's lane frame."""
        r,w=self.c.road,self.c.world
        if (s.planar>=.14 or q.real<=32+a.error or not hasattr(r,'deck')
                or not 0<=s.t-a.stamp<=.15 or a.police or self.threats
                or not self.best or abs(self.best.curve.goal)<=2.8):
            return False
        side=-1 if self.best.curve.goal>0 else 1
        if w.gaps[side]<3:
            return False
        j=min(range(i,min(i+60,self.c.end)+1),key=lambda j:abs(a.pos-r.p[j]))
        u=a.velocity/r.f[j]
        return (j-i>=32 and abs(a.pos-r.p[j])+a.error<1.6 and
                abs(a.height-r.deck[j]-.42)<.8 and (a.heading/r.f[j]).real>.95
                and u.real>2 and abs(u.imag)<1.2)

    def recheck_flank(self,s,i,e):
        """Restore exclusions from identity, never motion or clearance.

        An interrupted overtake used to lose the rear veto unless another
        55 m full-speed pass was immediately available. Resolve the actor
        first. The ordinary sweep then decides how far we can go.
        """
        if not self.race_car or not self.resume_pass:
            return
        keys,side,_=self.resume_pass
        w=self.c.world
        if e*side<1.55:
            return
        self.flank_side=side
        if not 0<=s.t-w.stamp<=.15:
            return
        missing=keys-w.observed
        if missing and (missing.intersection(w.tracks) or w.gaps[-side]<3
                        or any(i<self.resume_floor.get(k,float('inf'))
                               for k in missing-self.resume_behind)):
            return
        # An absent ID on its own never means a clear return. The new
        # observer must have accumulated three fresh inward gap sweeps.
        for key in keys-missing:
            a=w.tracks[key]
            if a.police or a.pedestrian or not 0<=s.t-a.stamp<=.15:
                return
        for key in keys-missing:
            self.waiting[key]=i
            self.reservations[key]=w.tracks[key]
        self.resume_pass=None

    def observe(self,s,i):
        w,r=self.c.world,self.c.road
        turning=None
        # Positive clearance or observed departure required before returning.
        for key,a in w.tracks.items():
            if key not in w.observed or a.pedestrian:
                continue
            q=(a.pos-r.p[i])/r.f[i]
            v=a.velocity/r.f[i]
            if key in self.waiting:
                if q.real<-8-a.error:
                    self.passed.add(key)
                    self.waiting.pop(key)
                    self.diverging.pop(key,None)
                elif ((q.real>32 and v.real>s.planar+1 and abs(v.imag)<1.2)
                        or self.pulling_away(s,i,a,q)):
                    self.departed.add(key)
                    self.waiting.pop(key)
                    self.diverging.pop(key,None)
                else:
                    # A lead can take a different branch. Require two
                    # observations moving clear of the whole local road,
                    # including the return, not just the current tangent.
                    start=max(0,i-12)
                    corridor=r.p[start:min(self.c.end,i+48)+1:2]
                    now=min(abs(a.pos-p) for p in corridor)
                    later=min(abs(a.pos+.65*a.velocity-p) for p in corridor)
                    # A braking escape can select a wide line while the
                    # vehicle is still in its own lane. A lead taking the
                    # opposite turn may leave the sensor before 10 m. Only
                    # offer cancellation on two measured outward poses.
                    old=self.reservations.get(key)
                    if (len(self.waiting)==1 and old and self.best and not self.threats
                            and not (a.police or old.police or old.pedestrian)
                            and .08<=a.stamp-old.stamp<=.20 and 0<=s.t-a.stamp<=.12
                            and 8<=q.real<=25 and now>5.5+a.error and later>10+a.error
                            and abs(self.best.curve.goal)>2.8 and q.imag*self.best.curve.goal<0):
                        side=1 if q.imag>0 else -1
                        before=min(abs(old.pos-p) for p in corridor)
                        if (before>4.5+old.error and now-before>.7
                               and ((a.pos-old.pos)/r.f[i]).imag*side>.7
                               and all((b.velocity/r.f[i]).imag*side>5
                                       and (b.heading/r.f[i]).imag*side>.75
                                       and abs(b.height-s.z)<2 for b in (old,a))):
                            turning=key
                    if now>10+a.error and later>now+2:
                        since=self.diverging.setdefault(key,a.stamp)
                        if .08<=a.stamp-since<=.38:
                            self.departed.add(key)
                            self.waiting.pop(key)
                            self.diverging.pop(key)
                        elif a.stamp-since>.38:
                            self.diverging[key]=a.stamp
                    else:
                        self.diverging.pop(key,None)
            elif (self.best and (abs(self.best.curve.goal)>2.8 or isinstance(self.best.curve,Centerline))
                  and 0<=q.real<=30
                  and (a.heading/r.f[i]).real>.65
                  and abs(q.imag)<2.35 and -.8<v.real<max(3,s.planar+1)
                  and abs(v.imag)<1.5 and abs(a.height-s.z)<3):
                self.waiting[key]=i
            if key in self.waiting:
                self.reservations[key]=a
        self.reservations={k:v for k,v in self.reservations.items() if k in self.waiting}
        if i>self.high:
            self.high=i
        if self.failed and self.high>max(self.failed)+30:
            self.retries=0
            self.swaps=[]
            self.failed.clear()
            self.attempts.clear()
        return turning

    def outside_return(self,s,i,e):
        """At a split, a reserved lead can move beyond the passing car.

        Two distinct, fresh sweeps must locate *every* reserved vehicle
        outside the flank. This only permits testing an inward path. It
        does not remove an actor from the swept collision calculation.
        """
        w,r=self.c.world,self.c.road
        side=1 if e>0 else -1
        prior,self.outer_tracks=self.outer_tracks,{}
        if (not self.sprint_car or self.threats or self.resume_pass or not self.best
                or self.best.reason!='split' or isinstance(self.best.curve,Centerline)
                or self.best.curve.goal*side<2.55 or not 2.6<=abs(e)<=5.1
                or not self.waiting or not self.waiting.keys()<=w.observed
                or self.c.end-i<70 or not 0<=s.t-w.stamp<=.13 or w.gaps[-side]<3
                or s.air or s.planar<6 or abs(s.fz)>.08):
            return False
        ready=True
        for key in self.waiting:
            a=w.tracks[key]
            q=(a.pos-r.p[i])/r.f[i]
            if (a.pedestrian or a.police or a.stamp!=w.stamp or abs(a.turn_rate)>.12
                    or not 4<q.real<60 or a.error>.55):
                return False
            j=i+round(q.real)
            offset=((a.pos-r.p[j])/r.f[j]).imag
            v=a.velocity/r.f[j]
            if (abs(a.height-s.z)>2 or (a.heading/r.f[j]).real<.97 or v.real<1
                    or not -.25<=v.imag*side<=1.5
                    or min(side*q.imag,side*offset)-abs(e)<2.8+a.error):
                return False
            previous=prior.get(key)
            if previous and previous[0]==side and 0<=a.stamp-previous[2]<=.20:
                first=previous[1]
            else:
                first=a.stamp
            self.outer_tracks[key]=(side,first,a.stamp)
            ready &= a.stamp-first>=.075
        return ready

    def gap_return(self,s,i,e,heading,bands,bodies,turning=None):
        """Require positive observations of the space for a specific return."""
        w,r=self.c.world,self.c.road
        side=-1 if e>0 else 1
        # Cancel only while still in the original lane. A displaced
        # pass continues to require the usual flank or departure checks.
        abort=(turning in self.waiting and turning in w.observed and len(self.waiting)==1
               and abs(e)<.5 and s.planar<=9)
        on_line=(self.best and isinstance(self.best.curve,Centerline) and
                 abs(e-self.best.curve.goal)<.3)
        if ((abs(e)<2.6 and not on_line and not abort) or abs(heading)>.15 or s.t-w.stamp>.15
                or abs(r.k[i])>.025 or set(self.reservations)!=set(self.waiting)):
            return
        p=complex(s.x,s.y)
        f=complex(s.fx,s.fy)
        outside=self.outside_return(s,i,e)
        for key,a in self.reservations.items():
            if abort or outside:
                continue
            if key in w.observed:
                # An abandoned pass can finish BEHIND a positively observed
                # lead. Require even a stationary lead to be outside the
                # delayed emergency stop. The return itself must still fit.
                q=(a.pos-p)/f
                u=a.velocity/f
                if (s.t-a.stamp>.15 or (a.heading/f).real<.9 or abs(u.imag)>1.5
                        or u.real<s.planar or q.real<9+a.error+stopping(
                            s.planar,s.t-a.stamp,self.lag,self.brake,self.power)):
                    return
            elif key in w.tracks or ((a.pos-p)/f).real>0 or w.gaps[side]<3:
                # Absence alone never resolves a lost identity.
                return
        length=max(14.,max(9.,s.planar)*sqrt(5.78*abs(e)/6.4))
        curve=Curve(i,e,tan(heading),0.,length,self.lag*s.planar)
        if abort and any(abs(curve.offset(i+j))>.6 for j in range(int(length+curve.delay)+2)):
            return
        limit=min(self.c.end,i+length+curve.delay+6)
        if bands[-1][0]<limit:
            return
        opt=self.assess(s,i,e,curve,bands,bodies)
        if outside and (opt.reason not in ('body','range','goal') or opt.graze_m
                        or not opt.cost<float('inf')
                        or opt.limit<s.planar-.5 or opt.room<self.best.room+4
                        or abs(heading)>.07):
            return
        if opt.room>=max(limit-i-1,stopping(s.planar,0,self.lag,self.brake,self.power)):
            if outside:
                self.merge_intent=(-side,limit,s.t+2.8,frozenset(self.waiting))
            return opt

    def complete_return(self,s,i,e,heading,bands,bodies):
        """Finish an inward move before reassessing a new passing lane."""
        side,end,until,keys=self.merge_intent
        w=self.c.world
        if (not self.sprint_car or i>=end or s.t>=until or e*side<.65
                or self.waiting or self.threats or self.resume_pass or self.c.parking):
            self.merge_intent=None
            return
        if (s.air or abs(heading)>.18 or not 0<=s.t-w.stamp<=.15
                or w.gaps[-side]<2 or not keys<=w.observed):
            return
        for key in keys:
            a=w.tracks[key]
            if (a.police or a.pedestrian or a.stamp!=w.stamp or
                    ((a.pos-self.c.road.p[i])/self.c.road.f[i]).imag*side<abs(e)+2.5+a.error):
                return
        c=self.best and self.best.curve
        if not c or c.goal or c.rejoin or abs(c.offset(i)-e)>.65 or abs(c.angle(i)-heading)>.1:
            # After a hitch only the pending manoeuvre survives. Start
            # with a new curve, including steering latency, from this pose.
            length=max(14.,max(9.,s.planar)*sqrt(5.78*abs(e)/6.4))
            c=Curve(i,e,tan(heading),0.,length,self.lag*s.planar)
        opt=self.assess(s,i,e,c,bands,bodies)
        if (opt.reason in ('range','body','goal') and opt.cost<float('inf') and not opt.graze_m
                and opt.room>=max(c.start+c.delay+c.length-i+4,
                                  stopping(s.planar,0,self.lag,self.brake,self.power))):
            return opt

    def split_room(self,s,i,curve):
        """Latest safe start of a return from a lane with a different exit."""
        if (abs(curve.goal)<=2.8 and not isinstance(curve,Centerline)
                and not (self.flank_side and curve.goal*self.flank_side>0)) or curve.rejoin:
            return float('inf')
        side=1 if curve.goal>0 else -1
        exits=getattr(self.c.road,'split',{}).get(side)
        if not exits:
            return float('inf')
        v=max(9.,s.planar)
        change=max(14.,v*sqrt(5.78*abs(curve.goal)/6.4))
        return max(0.,exits[i]-self.half-change-v*self.lag)

    def return_reserved(self,s,i,e,curve):
        # At a multi-lane fork the last compatible exit may be beyond
        # the 86 m sensor horizon. Reserve the outbound transition, time
        # alongside and return before we leave the original lane.
        if self.waiting or abs(e)>2.55 or (abs(curve.goal)<=2.8 and not isinstance(curve,Centerline)):
            return True
        side=1 if curve.goal>0 else -1
        exits=getattr(self.c.road,'split',{}).get(side)
        v=max(10.,s.planar)
        change=max(15.,v*sqrt(5.78*abs(curve.goal)/6.4))
        outbound=max(change,curve.start+curve.length+curve.delay-i)
        alongside=max(12.,1.3*v)
        needed=outbound+alongside+change+2*self.half+v*self.lag
        if exits and exits[i]<needed:
            return False
        # Even without a fork, the inside parallel line can pinch to
        # an impossible radius. A pass commits until the observed
        # vehicle is clear, so reserve the entire trip back to centre.
        road=self.c.road
        mapped=getattr(road,'opposing',{}).get(side,())
        j=bisect_left(mapped,i-6)
        if (j<len(mapped) and mapped[j]<i+needed+6 and
                (getattr(s,'seq',None),i,curve) not in self.outbound):
            return False
        if hasattr(road,'k'):
            end=min(road.end,i+int(needed)+1)
            if any(abs(k)>.065 or k*curve.goal>.19 for k in road.k[i:end+1]):
                return False
            # On the inside of a winding fork, a tangent projection can
            # promise an empty lane as soon as the lead rounds the bend.
            # A close, pace-matched car will still be alongside at the
            # exit. Keep following until there is room to gain on it.
            if (self.wide>=1 and exits and exits[i]<=140 and abs(e)<1.5 and
                    side*sum(road.k[i:min(i+80,i+int(exits[i]))])>1.57):
                f=road.f[i]
                for actor in self.c.world.tracks.values():
                    q=(actor.pos-road.p[i])/f
                    if (not actor.pedestrian and abs(actor.height-s.z)<2 and
                            0<q.real<18 and abs(q.imag)<2.4 and (actor.heading/f).real>.85
                            and (actor.velocity/f).real>=max(3,s.planar-1.5)):
                        return False
        return True

    def crowded_fork(self,s,i):
        """Observed stationary pedestrians beyond a stopped approach queue."""
        w,r=self.c.world,self.c.road
        if (self.waiting or self.threats or self.wide<1 or
                not hasattr(r,'junction') or not 0<r.junction[i]<=30):
            return ()
        people=[]
        cars=[]
        f=r.f[i]
        for key,a in w.tracks.items():
            if (key not in w.observed or a.police or abs(a.height-s.z)>2
                    or abs(a.velocity)>.35 or not 0<=s.t-a.stamp<=.20):
                continue
            d=(a.pos-r.p[i])/f
            if not 0<d.real<45:
                continue
            if a.pedestrian and 2.3<abs(d.imag)<6:
                people.append(d)
            elif not a.pedestrian and abs(d.imag)<2.4 and (a.heading/f).real>.88 and a.still_s>=.2:
                cars.append(d.real)
        if not cars:
            return ()
        return tuple(p for p in people if 4<p.real-min(cars)<20)

    def reserve_return(self,s,i,bands,best):
        # Keep the current return feasible for one more decision when
        # the passing strip ends just beyond a slow lead. Otherwise throttle
        # overshoot can force a last-second swerve into that closing strip.
        if (self.waiting or self.threats or best.reason!='body' or best.room>=40
                or abs(best.curve.goal)>2 or s.planar<4 or self.wide<1):
            return
        w,r=self.c.world,self.c.road
        last=i
        for key,a in w.tracks.items():
            if (key not in w.observed or a.pedestrian or a.police or abs(a.velocity)>3
                    or abs(a.height-s.z)>2 or abs(a.pos-r.p[i])>52 or not 0<=s.t-a.stamp<=.2):
                continue
            j=min(range(i,min(i+48,r.end)+1),key=lambda x:abs(r.p[x]-a.pos))
            if (j>i+3 and abs(a.pos-r.p[j])<=2.4 and (a.heading/r.f[j]).real>.9):
                last=max(j,last)
        if last==i:
            return
        for y in (-3.65,3.65):
            def fits(intervals):
                return any(lo+self.wide+.10<=y<=hi-self.wide-.10 for lo,hi,_ in intervals)
            if (any(last-6<=j<=last+3 and fits(v) for j,v,_ in bands)
                    and sum(last+3<j<last+30 and not fits(v) for j,v,_ in bands)>=2):
                best.limit=min(best.limit,speed_limit(best.room,.20,self.brake,self.power,self.lag))
                return

    def pinched_restart(self,s,i,e,bands,option):
        """A short clear prefix on a closing flank isn't a way back."""
        if (s.planar>.14 or abs(e)<2.5 or self.waiting or self.threats
                or self.c.end-i<=25):
            return False
        if not self.c.world.tracks:
            # A narrowing verge needs the close rear-to-front scan even on
            # an empty road. A divider *between* us and the centre needs
            # the ordinary split survey instead. Do not span that gap.
            if (not self.sprint_car or option.reason!='edge' or option.room>=5
                    or abs(e)>3.6 or self.c.transient or not bands
                    or not any(lo<=min(0.,e) and hi>=max(0.,e)
                               for lo,hi,_ in bands[0][1])):
                return False
        need=max(16.,10*sqrt(5.78*abs(e)/6.4))+self.half
        for station,intervals,age in bands:
            if station-i>need:
                break
            if not any(lo+self.wide+.10<=e<=hi-self.wide-.10 for lo,hi,_ in intervals):
                # The vehicle must already have a swept, inward line
                # through the pinch before moving off beside the lead.
                return (option.room<station-i or
                        abs(option.curve.offset(station))>=abs(e))
        return False

    def assess(self,s,i,e,curve,bands,bodies,*,brush=False,restart=False):
        r=self.c.road
        p=complex(s.x,s.y)
        f=complex(s.fx,s.fy)
        f/=abs(f)
        v=s.planar
        dist=t=age=effort=exposure=0.
        room=0.
        reason='range'
        width=margin=edge_margin=12.8
        row=0
        previous=i
        previous_band=None
        old=self.best.curve if self.best else None
        tracking=e-curve.offset(i)
        # Increase cornering demand only on a supported, nearly centred
        # route. Lane changes keep the normal lateral budget.
        turn=self.street_turn if (self.street_turn and not brush and not restart
             and not curve.rejoin and abs(curve.goal)<=1.65 and abs(tracking)<.65
             and not self.threats and not self.waiting and not self.c.world.tracks
             and not self.c.transient and not self.c.crests) else None
        extended=bands[-1][0]-i>86 and getattr(self.c,'sprint',False)
        sprint=self.sprint_car
        # The forward rays are centred on the car. A settled racing
        # line can have the same support as a centred one. An ongoing
        # transition, reserved pass or short sweep cannot earn that speed.
        through=abs(curve.goal)<.4 and abs(e)<.4
        if (extended and sprint and not through and
                (abs(curve.goal)<=1.65 or (abs(curve.goal)<=4.65 and self.c.long_range
                 and self.c.end-i>180 and not isinstance(curve,Centerline)))
                and abs(e-curve.goal)<.25 and not curve.rejoin
                and abs(curve.offset(i)-curve.goal)<.08 and abs(curve.angle(i))<.01
                and not self.resume_pass and not self.flank_side
                and not self.c.transient and not self.c.crests and not s.air
                and all(self.remote_track(s,i,key,a) for key,a in self.c.world.tracks.items())):
            through=True
        # At high speed the Hoon weaves a few decimetres around its
        # offset. A small correction on an empty straight is not a
        # fresh lane change. Charge the complete lateral uncertainty
        # against BOTH the ground strip and the live ray footprint.
        drift_margin=0.
        if (not through and extended and sprint and self.c.long_range
                and not self.waiting and not self.threats and not self.flank_side
                and not self.resume_pass and not self.c.world.tracks
                and not self.c.transient and not self.c.crests and not self.c.hits
                and not curve.rejoin and not isinstance(curve,Centerline)
                and not s.air and self.c.end-i>180 and 24<=v
                and abs(curve.goal)<=4.65-.46 and abs(e-curve.goal)<.46
                and abs(curve.offset(i)-curve.goal)<.46 and abs(curve.angle(i))<.016
                and abs(tracking)<.46 and abs(s.fz)<.035
                and max(map(abs,r.k[i:i+100]))*v*v<3.):
            drift_margin=max(abs(e-curve.goal),abs(tracking),abs(curve.offset(i)-curve.goal))
            through=True
        open_run=extended and through and not self.waiting
        if open_run and self.threats:
            from pursuit import pulling_away
            open_run=(sprint and self.c.long_range and not self.c.transient
                      and not self.c.crests and not self.c.hits and not s.air
                      and pulling_away(self.c.world,s,self.threats))
        if (open_run and sprint and hasattr(r,'junction') and r.junction[i]<=99):
            # Keep a crossing within normal cruise. The new scan can
            # preserve approach momentum only with fresh empty traffic.
            open_run=False
        target=self.open_speed if open_run else self.cruise
        graze=(set() if sprint and not brush and not self.threats and
               not self.resume_pass and not self.flank_side and
               not self.c.transient and not self.c.parking and self.c.end-i>30
               and not self.waiting and abs(curve.goal)>1.5 and not curve.rejoin
               and not isinstance(curve,Centerline) and 0<=s.t-self.c.world.stamp<.13
               and getattr(s,'hp',0)>25 else False)
        depth=0.
        shortcut=0.
        speed=target
        aligned=True
        # Use metric segment lengths even on shortened, smoothed GPS corners.
        # An edge recovery measured metre-spaced sections. Use
        # every one for the return, including the rows at our old pose.
        step=1 if restart else 2
        for j in range(i+1,bands[-1][0]+step,step):
            j=min(j,bands[-1][0])
            while bands[row][0]<j:
                row+=1
            st,intervals,dt=bands[row]
            y=curve.offset(j)+tracking*max(0,1-(j-i)/12)
            slope=curve.angle(j)
            k=r.k[j]+(curve.offset(j+2)-2*curve.offset(j)+curve.offset(j-2))*.25
            den=1-r.k[j]*y
            if den<.5 or abs(k/den)>self.max_curvature:
                reason='bend'
                break
            k/=den
            body=self.wide*abs(cos(slope))+.10+abs(sin(slope))*self.half+drift_margin
            if extended and j-i>=58:
                aligned=aligned and self.c.in_beams(j,y,body)
                if j-i>86 and not aligned:
                    reason='range'
                    break
            # A route can split around an island. Test the branch under
            # this footprint and forbid jumping across an unsupported gap
            # between two consecutive cross sections.
            edge=-1.
            for lo,hi,h in intervals:
                edge=min(hi-y,y-lo)-body
                if edge>=0:
                    break
            if (edge<0 and sprint and not self.waiting and not self.threats
                    and not self.resume_pass and not self.c.transient
                    and not curve.rejoin and abs(curve.goal)<=.65
                    and .35<abs(e)<2.8 and abs(y)<=abs(e)+.22
                    and s.planar<6 and not s.air and abs(s.fz)<.1
                    and self.c.end-i>20 and st-i<=6 and 0<=dt<.45
                    and 0<=s.t-self.c.world.stamp<.16):
                # Recover onto the road across a measured sloping kerb.
                # Keep the centre on the connected strip and the original
                # swept vehicle size for every obstacle and actor below.
                side=1 if e>0 else -1
                lo,hi,h=intervals[0]
                outer=hi if side>0 else lo
                row_data=self.c.rows.get(st)
                if (row_data and lo<=min(y,e,0) and hi>=max(y,e,0)
                        and side*(outer-e)>.55 and hi-lo>=2*self.wide
                        and row_data.bevel(side,outer,h,body+side*(y-outer))):
                    edge=0.
                    speed=min(speed,kerb_speed(self.response.heave) if sprint else 4.)
            if edge<0:
                reason='edge'
                break
            if previous_band:
                start,a,b,height=previous_band
                if (min(hi,b)-max(lo,a)<2*self.wide or
                        abs(h-height)>.34+.30*(st-start)):
                    reason='edge'
                    break
            previous_band=st,lo,hi,h
            q=r.p[j]+1j*y*r.f[j]
            g=r.f[j]*complex(cos(slope),sin(slope))
            ds=abs(q-p)
            if ds<.01:
                continue
            # Time of flight with a bounded acceleration and curve speed.
            budget=self.lateral
            if turn and abs(r.k[j])>=.015 and k*r.k[j]>0 and edge>=.8 and hi-lo>=7:
                budget=turn
            cap=min(target,self.corner_entry*sqrt(budget/max(.0001,abs(k))))
            # On a measured, continuous strip grade alone is not an obstacle.
            # Retain measured support, convex crest, curvature and body sweeps.
            if j<=self.c.ramp and not sprint:
                cap=min(cap,10.5)
            if cap<speed:
                speed=min(speed,sqrt(cap**2+2*self.brake*max(0,dist-self.brake_preview*s.planar)))
            nv=max(sqrt(max(0,v*v-2*self.brake*ds)),min(cap,sqrt(v*v+2*self.power*ds)))
            nt=t+2*ds/max(2,v+nv)
            chord=f+g
            if abs(chord)<1.8:
                reason='turn'
                break
            chord/=abs(chord)
            swing=abs((g/chord).imag)
            bucket=bodies[(j-i)//6]
            half=self.half+.15+swing*self.wide
            wide=self.wide+.10+swing*self.half+abs(k)*ds**2/8
            hit,clear=contact(p,q,chord,h+.42,t,nt,bucket,half,wide,brush=brush,graze=graze)
            if clear<0:
                depth=max(depth,-clear)
                clear=0.
            if (hit and dist<2 and self.civilian_weight<1 and self.wide>=1.
                    and not self.waiting and s.planar<1.5 and not curve.goal
                    and abs(k)<.01 and swing<.01):
                # At walking pace spend only the extra lateral comfort
                # allowance. Preserve the swept hull, swing and uncertainty.
                hit,clear=contact(p,q,chord,h+.42,t,nt,bucket,half,wide,creep=True)
                if not hit:
                    speed=min(speed,1.)
            if hit:
                reason='body'
                break
            if abs(k)*s.planar**2>8 and dist<self.lag*s.planar:
                speed=min(speed,cap)
            if sprint and j-i<=60:
                shortcut+=abs(r.p[j]-r.p[previous])-ds
            dist+=ds
            age=max(age,dt)
            width=min(width,hi-lo)
            margin=min(margin,edge,clear)
            edge_margin=min(edge_margin,edge)
            effort+=abs(k)*ds
            # Prefer a tracking reserve on both sides well before a
            # rapidly narrowing strip reaches the steering preview.
            exposure+=ds*max(0,.93-edge)**2/(1+dist/32)
            p,f,v,t=q,g,nv,nt
            previous=j
            if j==bands[-1][0]:
                break
        # The body sweep already includes the nose. Range/edge must reserve it.
        if previous==self.c.end:
            reason='goal'
        room=max(0,dist-(.8 if reason in ('body','goal') else self.half+.3))
        lateral=min(turn or 6.6,abs(r.k[i])*s.planar**2)
        brake=min(self.brake,sqrt(8**2-lateral**2))
        limit=speed_limit(room,0,brake,self.power,self.lag)
        speed=min(speed,limit)
        switch=abs(old.goal-curve.goal) if old else 0
        # Reward reachable progress. A little extra room beyond stopping
        # range matters less than a centred, smooth, committed trajectory.
        progress=min(previous-i, max(35,stopping(s.planar,0,self.lag,brake,self.power)+13))
        # Preserve a smaller reward beyond the braking horizon to start
        # a lane change while its curvature and entry speed are feasible.
        progress+=.25*min(22,previous-i-progress)
        offset_cost=self.pass_cost if abs(curve.goal)>2.8 and not self.waiting else .65
        clearance=self.clearance/(.5+margin)
        if self.civilian_weight<1 and margin<edge_margin:
            # All swept collision and road constraints have already been
            # applied. Discount only extra comfort space beside civilian
            # traffic, never the cost of tracking close to a road edge.
            clearance=max(self.clearance/(.5+edge_margin),clearance*self.civilian_weight)
        terminal=max(0,abs(curve.offset(self.c.end))-.4)*max(0,1-(self.c.end-i)/70)*4
        if sprint:
            cost=sprint_cost(progress,room,speed,effort,exposure,curve.goal,switch,
                             clearance,age,reason,max(-5.,min(5.,shortcut)),depth)+terminal
            # Re-fitting the same pass from the current pose also resets
            # its steering delay. The longer, later curve can buy a higher
            # instantaneous speed every tick without ever moving across.
            # Charge one real delay when replacing a live transition.
            if (old and curve!=old and not old.rejoin and abs(old.goal)>1.5
                    and old.goal*curve.goal>0 and abs(old.goal-e)>.6
                    and old.start<i<old.start+old.delay+old.length
                    and abs(old.offset(i)-e)<.65 and self.c.world.tracks):
                cost+=min(7.,s.planar*self.lag)
        else:
            cost=(-progress-.42*speed+offset_cost*abs(curve.goal)+1.4*effort+.65*exposure+
                  self.commitment*switch+(.38 if old and curve!=old else 0)+
                  clearance+age+terminal)
        if self.threats and room>10 and not self.waiting:
            from pursuit import exposure as intercept_cost
            cost+=intercept_cost(r,i,curve,s,self.threats)
        if curve.rejoin and 1.7<abs(curve.goal)<2.8 and self.race:
            # Never buy a partial apex. The return must still be clear on
            # each replan, even after we are committed to the bend.
            if (reason not in ('range','goal') or previous<curve.merge+curve.rejoin
                    or self.waiting or self.threats or margin<.35 or exposure>1.):
                cost=float('inf')
            else:
                saved=sum(curve.offset(j)*r.k[j] for j in range(i,previous,2))*2
                cost-=min(5.5 if self.full_send else 4.,max(0,saved)*4.5)
        # Prefer a gentle inside line through an observed clear sweeper.
        # Keep tight junctions, short stops and blocked landings neutral.
        if (self.race and room>46 and abs(curve.goal)<=1.65 and
                self.c.end-i>65 and margin>.45 and not self.waiting):
            bend=sum(r.k[i+14:i+42])
            if .18<abs(bend)<.8:
                cost-=min(1.4,abs(bend)*3)*curve.goal*(1 if bend>0 else -1)
        # A distant low-resolution strip can make a wide lateral
        # offset appear spacious just before its branch diverges.
        # Prefer alignment without relaxing any footprint test.
        # Offer smaller corrections for displaced corner references.
        if self.tight_approach and not self.waiting:
            cost+=4*max(0,min(1.6,abs(curve.goal))-.55)
        if hasattr(r,'junction') and (abs(curve.goal)>2.8 or isinstance(curve,Centerline)
                                      or self.flank_side and curve.goal*self.flank_side>0):
            # Before committing to a pass, account for returning to the
            # connected successor. A clear adjacent strip may terminate
            # against a gore or lead into a different intersection arm.
            reach=max(0,curve.start+curve.length+curve.delay-i)
            merge=max(14.,max(9.,s.planar)*sqrt(5.78*abs(curve.goal)/6.4))
            if r.junction[i] < reach+merge+self.half and not curve.rejoin:
                cost+=max(0,progress-min(progress,r.junction[i]-merge-self.half))
            # The adjacent lane can be clear all the way through a fork
            # while leading to the wrong street. Reserve the return before
            # entering and preserve braking distance if the gap closes.
            deadline=self.split_room(s,i,curve)
            if deadline<room:
                if abs(e)<1.5 and deadline<reach+2*self.half:
                    cost=float('inf')
                room=deadline
                speed=min(speed,speed_limit(room,0,brake,self.power,self.lag))
                cost+=max(0,progress-room)
                reason='split'
        if reason=='goal' and r.end==self.c.end:
            miss=abs(p-r.goal)
            if getattr(r,'stop_bound',None) or getattr(r,'kerb_bound',None):
                # The reference extends past this pin for braking. Score
                # the predicted stop, not the far end of the runout.
                pin=(r.goal-r.p[-1])/r.f[-1]
                miss=abs(curve.offset(r.end+pin.real)-pin.imag)
            cost+=3*max(0,miss-2.5)
            if miss>4 or abs(curve.offset(r.end))>2:
                cost+=12
        return Option(curve,room,speed,cost,reason,age,width,exposure,depth)

    def successor(self,s,i,p,f,distance,k=0,*,restart=False):
        """Will backing along verified history open a forward departure?"""
        from copy import copy
        trial=copy(s)
        q,f=reverse_pose(p,f,distance,k)
        trial.x,trial.y=q.real,q.imag
        trial.fx,trial.fy=f.real,f.imag
        road=self.c.road
        try:
            start,e=road.project(q,f,i)
        except ValueError:
            return
        # For a measured edge recovery, begin at the actual departure
        # rows. Do not apply the narrowing ahead to the whole retreat.
        if restart and not i-3<=start<i:
            return
        bands=self.c.sections(s,start if restart else i,e,branches=True)
        if not bands or bands[-1][0]-i<8:
            return
        bodies=nearby(road,start,bands[-1][0],list(objects(self.c,s)))
        candidates=[]
        for curve in self.targets(start,e,phase(f/road.f[start]),trial,0):
            if restart and (abs(curve.goal)>1.6 or abs(curve.goal)>=abs(e)):
                continue
            if curve.start!=start or any(abs(i-j)<8 and abs(curve.goal-g)<.7
                                         for j,g in self.attempts):
                continue
            # The first forward curve after a retreat can become the
            # committed pass. Apply the same fork and oncoming-lane
            # reservation as a forward departure before we reverse.
            if not self.return_reserved(trial,start,e,curve):
                continue
            opt=self.assess(trial,start,e,curve,bands,bodies,restart=restart)
            if opt.room>distance+6:
                candidates.append(opt)
        if candidates:
            return min(candidates,key=lambda o:o.cost)

    def commit(self,s,i,opt):
        # Count rapid side changes over a short stretch. Release a stopped
        # car only after repeated agreement on a useful forward prefix.
        self.swaps=[j for j in self.swaps if i-j<18]
        if self.best and opt.curve.goal*self.best.curve.goal<-.5:
            self.swaps.append(i)
        self.best=opt
        if len(self.swaps)<=3:
            self.stable=None
            return
        # A goal sweep reaches the last section by definition. Its room
        # already reserves 0.8 m for braking, so comparing it to the full
        # remaining station count can latch a stopped car indefinitely.
        if s.planar>.14 or opt.limit<2 or (getattr(opt,'reason',None)!='goal' and opt.room<min(9,self.c.end-i)):
            self.stable=None
            return
        goal=opt.curve.goal
        if self.stable is None or abs(goal-self.stable[1])>.5 or s.t-self.stable[2]>.25:
            self.stable=(s.t,goal,s.t)
            return
        start,held,_=self.stable
        self.stable=(start,held,s.t)
        if s.t-start>=.55:
            self.swaps.clear()
            self.stable=None

    def seated(self,s,key,actor):
        # Only waive a duplicate tactical veto. objects() keeps both
        # collision envelopes. A dismount, dropout or stale pair revokes it.
        w=self.c.world
        return (self.full_send and self.wide>=1 and actor.pedestrian and
                getattr(actor,'mounted',False) and not actor.police and
                key in w.observed and actor.stamp==w.stamp and 0<=s.t-w.stamp<=.13)

    def centerline(self,s,i,e,heading,yaw,bands,bodies):
        """Fit the midpoint of two fresh rows. Only a complete normal
        sweep may establish this pass, never the low-speed brush test.
        """
        r,w=self.c.road,self.c.world
        if (not self.sprint_car or self.waiting or self.threats
                or self.c.transient or self.c.end-i<=85
                or abs(e)>2.75 or abs(heading)>.10 or abs(yaw)>.14
                or s.planar<5 or bands[-1][0]-i<55
                or max(map(abs,r.k[i:i+62]))>.009):
            return
        rows=[]
        for key,a in w.tracks.items():
            if self.seated(s,key,a):
                continue
            age=s.t-a.stamp
            v=a.velocity/r.f[i]
            q=(a.pos-r.p[i])/r.f[i]+v*age
            # Only exclude objects moving away outside the entire local
            # decision corridor. All objects remain in the timed sweep.
            if (q.real>95 and v.real>=0 or q.real<-16 and v.real<=0
                    or abs(q.imag)>12+a.error and q.imag*v.imag>=0):
                continue
            if (key not in w.observed or not 0<=age<=.13 or a.police or a.pedestrian
                    or abs(a.height-s.z)>2 or abs(a.turn_rate)>.04
                    or (a.heading/r.f[i]).real<.995 or abs(v.imag)>.22 or v.real<0):
                return
            if q.real>85 or q.real<-14 and v.real<s.planar:
                continue
            # The neighbouring row can already be alongside when
            # a slow lead comes into view. Keep that row in both
            # the midpoint calculation and the timed collision sweep.
            if q.real<18 and abs(q.imag)<4.9:
                return
            rows.append((q,key,v.real))
        middle=[row for row in rows if abs(row[0].imag)<=1.1]
        if not middle:
            return
        lead,key,u=min(middle,key=lambda row: row[0].real)
        v=s.planar
        if u>v-3 or lead.real>60:
            return
        delay=v*self.lag
        drift=tan(heading+.5*self.lag*(yaw-v*r.k[i]))
        for side in (-1,1):
            adjacent=[q for q,_,_ in rows if 3.9<=side*q.imag<=7.
                      and (abs(q.real-lead.real)<18 or -10<q.real<=lead.real)]
            if not adjacent:
                continue
            outer=min(side*q.imag for q in adjacent)
            inner=max(side*q.imag for q,_,_ in middle)
            y=side*(outer+inner)/2
            # A verge can put us partway toward the gap before the rows
            # come into view. Still reject launches from the far flank.
            if (not 2.<=abs(y)<=3.35 or outer-inner<2*(self.wide+1.26)
                    or side*e<-.8 or side*e>abs(y)+.25):
                continue
            length=max(14.,v*sqrt(5.78*abs(y-e-delay*drift)/5.))
            length=max(length,min(length*1.35,lead.real-delay-7))
            c=Centerline(i,e,drift,y,length,delay)
            # Reserve room through the row and back beyond the lead.
            clear=(lead.real+9)*v/(v-u)
            need=clear+max(16.,1.7*v)
            if (hasattr(r,'junction') and r.junction[i]<need or
                    not self.return_reserved(s,i,0.,c) or self.split_room(s,i,c)<clear):
                continue
            o=self.assess(s,i,e,c,bands,bodies)
            if (o.reason=='range' and o.exposure<1. and o.limit>=v and
                    o.room>=max(clear+2,50.,stopping(v,0,self.lag,self.brake,self.power))):
                return o,key

    def remote_track(self,s,i,key,a):
        """Exclude only fresh, distant bystanders from tactical vetoes.
        Never remove them from the timed collision sweep or visibility checks.
        """
        if (not self.full_send or key not in self.c.world.observed or
                not 0<=s.t-a.stamp<=.15 or abs(a.turn_rate)>.08):
            return False
        r=self.c.road
        v=a.velocity/r.f[i]
        q=(a.pos-r.p[i])/r.f[i]+v*(s.t-a.stamp)
        end=q+4.6*v
        pad=a.error+2
        return (min(q.real,end.real)>max(96.,s.planar*4.6+12)+pad or
                max(q.real,end.real)<-18-pad or
                (q.imag*end.imag>0 and min(abs(q.imag),abs(end.imag))>14+pad))

    def passing_line(self,s,i,e,feasible):
        """Take a swept flank before the lead forces braking.

        Between consecutive passes we can still be several metres out.
        Recheck the return reservation as a new pass, never switch sides
        from out there, and leave rear clearance to observe().
        """
        r,w=self.c.road,self.c.world
        if (self.wide<1 or self.c.hits or self.c.end-i<=180 or
                abs((complex(s.fx,s.fy)/r.f[i]).imag)>.15 or
                max(map(abs,r.k[i:i+65]))*max(12,s.planar)**2>self.lateral):
            return
        old=self.best.curve if self.best else None
        if abs(e)>=1.5 and not (old and old.goal*e>0 and abs(old.goal)>2.8
                               and not old.rejoin and self.best.reason=='range'):
            return
        lead=None
        occupied=set()
        horizon=4.6 if self.full_send else 3.3
        for key,a in w.tracks.items():
            if self.seated(s,key,a) or self.remote_track(s,i,key,a):
                continue
            if (a.pedestrian or a.police or key not in w.observed or
                    not 0<=s.t-a.stamp<=.15):
                return
            q=(a.pos-r.p[i])/r.f[i]
            v=a.velocity/r.f[i]
            if q.real>85 or (key in self.passed and q.real<-8-a.error):
                continue
            # Full Send can use the opposite flank from fresh parallel
            # traffic. Keep every actor in the actual time/body sweep.
            # An unseen, turning or crossing vehicle gets no exemption.
            if (self.full_send and abs(a.height-s.z)<=2 and
                    (a.heading/r.f[i]).real>.985 and v.real>=0 and
                    abs(v.imag)<.35 and abs(a.turn_rate)<.04):
                age=s.t-a.stamp
                now=q+v*age
                error=a.error+1.5*age
                if now.real<0 and v.real+1<s.planar:
                    # Even if we brake hard, a receding follower must
                    # have room to stop after a delayed response.
                    reserve=max(0.,stopping(v.real,age)-s.planar**2/18)
                    if -now.real>8+error+reserve:
                        continue
                side=1 if now.imag>0 else -1
                near=min(now.imag*side,(now.imag+horizon*v.imag)*side)
                if near>max(0.,e*side)+self.wide+1.16+error+1.:
                    occupied.add(side)
                    continue
            if (abs(a.height-s.z)>2 or abs(q.imag)+a.error>1.55 or
                    (a.heading/r.f[i]).real<.96 or abs(v.imag)>.8 or
                    abs(a.turn_rate)>.12 or v.real<(2 if self.full_send else 4) or q.real<14):
                return
            if lead is None or q.real<lead[0]:
                lead=q.real,v.real
        if not lead:
            return
        gap,speed=lead
        # Do not pull out to chase a distant or pace-matched vehicle.
        # Full Send looks further ahead. Time at the flank's speed cap
        # is only an opportunity estimate, never a clearance guarantee.
        candidates=[]
        for o in feasible:
            curve=o.curve
            if (o.reason!='range' or o.exposure>.5 or curve.rejoin or abs(curve.goal)<3.5 or
                    o.limit<max(s.planar,speed+5) or o.room<65 or
                    (1 if curve.goal>0 else -1) in occupied or
                    abs(e)>.45 and e*curve.goal<0):
                continue
            meet=gap/(o.limit-speed)
            distance=meet*o.limit
            if (meet>horizon or
                    hasattr(r,'junction') and r.junction[i]<distance+2*o.limit or
                    not self.return_reserved(s,i,0.,curve)):
                continue
            if distance+2*self.half>o.room:
                # The eventual overlap is still beyond sight. Only set up
                # the shift if its entire transition AND a delayed stop fit
                # on this measured flank. Reassess from scratch next scan.
                if not self.pass_setup(s,i,e,o,lead,distance):
                    continue
            candidates.append(o)
        return min(candidates,key=lambda o:o.cost,default=None)

    def pass_setup(self,s,i,e,option,lead,distance):
        r,w=self.c.road,self.c.world
        gap,v=lead
        c=option.curve
        side=1 if c.goal>0 else -1
        if (not self.sprint_car or not hasattr(r,'deck') or self.c.transient
                or self.threats or self.waiting or self.resume_pass or self.flank_side
                or self.merge_intent or self.reservations or len(w.tracks)!=1
                or s.planar<18 or s.planar-v<6 or gap<35
                or w.gaps[side]<2 or option.exposure or option.graze_m
                or option.room<max(78,stopping(s.planar,.085,self.lag,self.brake,self.power)+4)
                or c.start+c.delay+c.length+self.half+3>i+option.room
                or abs(c.goal)>4 or abs(e)>.5 and e*c.goal<0):
            return False
        a=next(iter(w.tracks.values()))
        if (not a.ordinary_car or a.stamp!=w.stamp or abs(a.turn_rate)>.045
                or abs((a.velocity/r.f[i]).imag)>.65):
            return False
        # Beyond the sensor horizon require a straight, unsplit route
        # through the expected pass and return. No opposing-lane setup.
        span=int(distance+2.3*option.limit+2*self.half)+1
        exits=getattr(r,'split',{}).get(side)
        return (self.c.end-i>span and hasattr(r,'junction') and r.junction[i]>span
                and (not exits or exits[i]>span)
                and not any(i-6<=j<=i+span for j in getattr(r,'opposing',{}).get(side,()))
                and max(map(abs,r.k[i:i+span+1]))<.004)

    def continue_shift(self,s,i,e,feasible):
        """Keep a rolling overtake through the lag before the wheels turn.

        Re-fitting every sweep resets the quintic delay. Require the actual
        original curve to win a new body sweep, a stop and a return check.
        The normal rear reservation still starts at measured proximity.
        """
        if (not self.sprint_car or not self.best or self.best.reason!='range'
                or self.waiting or self.threats or self.resume_pass or self.c.transient
                or self.c.crests or self.c.parking or self.tight_approach):
            return
        old=self.best.curve
        if (old.rejoin or not 2.8<abs(old.goal)<=4.8 or abs(old.initial)>1.5
                or not 0<=i-old.start<old.length+old.delay or abs(e-old.offset(i))>.55
                or self.c.end-i<105 or not 6<=s.planar<=28):
            return
        r,w=self.c.road,self.c.world
        if (not hasattr(r,'deck') or not 0<=s.t-w.stamp<=.14
                or not 0<=s.seq-w.seq<=4 or s.air or abs(s.fz)>.06):
            return
        keep=next((o for o in feasible if o.curve==old and o.reason=='range'
                   and o.exposure<1 and o.width>=6 and o.room>=55 and not o.graze_m
                   and o.limit>=s.planar and o.cost<float('inf')),None)
        if not keep or not self.return_reserved(s,i,0.,old):
            return
        lead=None
        for key,a in w.tracks.items():
            if self.seated(s,key,a) or self.remote_track(s,i,key,a):
                continue
            if (key not in w.observed or a.pedestrian or a.police or a.pursuing
                    or not a.ordinary_car or a.stamp!=w.stamp or abs(a.turn_rate)>.08):
                return
            q=(a.pos-r.p[i])/r.f[i]
            u=a.velocity/r.f[i]
            if (abs(a.height-r.deck[i]-.42)>1.8 or (a.heading/r.f[i]).real<.965
                    or abs(u.imag)>.65 or u.real<0 or a.error>.4):
                return
            if 12<q.real<62 and abs(q.imag)<1.7 and 1<u.real<min(16,s.planar+1):
                if lead is None or q.real<lead[0]:
                    lead=q.real,u.real
            elif -12<q.real<65 and q.imag*old.goal>0:
                return
        if lead and keep.limit>=lead[1]+4 and self.rolling_space(s,i,keep,*lead):
            return keep

    def moving_pass(self,s,i,feasible):
        # Straight progress saturates at the braking horizon, even when
        # the lead will hold us below cruise for the entire next sector.
        # Value the additional swept distance on a clear, connected flank.
        blocked=[o.room for o in feasible if not o.curve.goal and o.reason=='body']
        road,w=self.c.road,self.c.world
        if self.race and self.wide>=1:
            e=((complex(s.x,s.y)-road.p[i])/road.f[i]).imag
            take=self.continue_shift(s,i,e,feasible) or self.passing_line(s,i,e,feasible)
            if take:
                feasible[:]=[take]
                return
            if abs(e)>=1.5:
                return
        # A moving lead can flicker in and out of the predicted sweep as
        # braking changes our arrival time. Keep a short, already-started
        # transition only when its original trajectory passes every fresh
        # feasibility check. Do not acquire an early reservation.
        old=self.best.curve if self.best else None
        keep=None
        if (old and abs(old.goal)>2.8 and not old.rejoin and self.wide>=1
                and self.best.reason=='range'
                and 0<i-old.start<min(old.length,1.2*s.planar)
                and old.goal*((complex(s.x,s.y)-road.p[i])/road.f[i]).imag>.15*abs(old.goal)
                and old.goal*(complex(s.fx,s.fy)/road.f[i]).imag>.015*abs(old.goal)
                and max(map(abs,road.k[i:i+65]))*s.planar**2<self.lateral):
            keep=next((o for o in feasible if o.curve==old and o.reason=='range'
                       and o.room>=65 and o.limit>=s.planar),None)
        if not blocked and not keep:
            return
        for key in w.observed:
            a=w.tracks.get(key)
            if (not a or a.pedestrian or a.police or abs(a.height-s.z)>2
                    or not 0<=s.t-a.stamp<=.15):
                continue
            q=(a.pos-road.p[i])/road.f[i]
            v=a.velocity/road.f[i]
            if (12<q.real<50 and abs(q.imag)<1.85 and (a.heading/road.f[i]).real>.94
                    and 4<v.real<self.cruise-6 and abs(v.imag)<1.5):
                if keep and 30<q.real<40 and v.real+2<s.planar and abs(v.imag)<.8:
                    feasible[:]=[keep]
                    return
                if not blocked:
                    continue
                for o in feasible:
                    gain=o.room-max(blocked)
                    if (abs(o.curve.goal)>2.8 and o.reason=='range' and gain>7
                            and o.limit>v.real+2):
                        o.cost-=min(14.,.55*gain+.4*(o.limit-v.real))
                break

    def leave_quarter(self,s,i,e,heading,bands,bodies,choices):
        """Clear a stationary neighbour behind one door on a supported tangent.

        A separate stopped car across the road still gets its full sweep.
        Aiming directly for lane centre can turn the tail into the neighbour.
        Fit a longer settling arc along the measured approach direction.
        """
        c,w,r=self.c,self.c.world,self.c.road
        if (not self.sprint_car or not choices or not all(
                o.reason=='body' and o.room<1 for o in choices)
                or self.waiting or self.threats or self.resume_pass or self.flank_side
                or self.tight_approach or c.transient or c.hits or c.crests
                or c.end-i<60 or not hasattr(r,'junction') or r.junction[i]<25
                or abs(heading)>.11 or max(map(abs,r.k[i:i+16]))>.015
                or s.air or abs(s.fz)>.06 or s.hp<25 or s.speed<-.08
                or not 0<=s.t-w.stamp<.13 or not 0<=s.seq-w.seq<=4):
            return
        active=self.squeeze_start
        if active:
            began,station,hp=active
            if not 0<=s.t-began<3.5 or s.hp<hp-.25 or s.planar>2.6:
                return
        elif s.planar>.14:
            return
        p,f=complex(s.x,s.y),complex(s.fx,s.fy)
        neighbour=None
        for key,a in w.tracks.items():
            q=(a.pos-p)/f
            if abs(q)>20:
                continue
            if (a.police or a.pedestrian or not a.ordinary_car or a.pursuing
                    or key not in w.observed or a.stamp!=w.stamp or a.error>.06
                    or abs(a.velocity)>.08 or abs(a.turn_rate)>.025
                    or abs(a.height-s.z)>.6 or a.still_s<.45):
                return
            if -6<q.real<-.6 and 2.25<=abs(q.imag)<3.1:
                if (neighbour is not None or (a.heading/f).real<.995
                        or q.imag*heading>0):
                    return
                neighbour=key,q
            elif abs(q.real)<8 and abs(q.imag)<3.15:
                return
        if neighbour is None:
            return
        key,q=neighbour
        slope=tan(heading)
        for length,factor in ((15.,.5),(22.,.5),(18.,.85)):
            goal=e+clamp(factor*length*slope,-1.3,1.3)
            if abs(goal)>2.65:
                continue
            curve=Curve(i,e,slope,goal,length,s.planar*self.lag)
            test=self.assess(s,i,e,curve,bands,bodies,brush=(key,))
            if test.room>=14 and test.limit>=4 and test.cost<float('inf'):
                test.limit=2.
                test.reason='squeeze'
                choices.append(test)
                return

    def force_gap(self,s,i,e,heading,bands,bodies,choices):
        """Spend a small amount of door clearance to escape a squeeze."""
        c,w,r=self.c,self.c.world,self.c.road
        if (not self.full_send or self.wide<1 or not choices or
                s.planar>4.5 or self.threats or c.transient or
                any(abs(p-complex(s.x,s.y))<14 for p,_,_ in c.hits.values()) or
                self.tight_approach or self.waiting or c.end-i<60 or
                not hasattr(r,'junction') or r.junction[i]<25 or
                abs(heading)>.07 or max(map(abs,r.k[i:i+16]))>.012 or
                max(o.room for o in choices)>6 or
                not any(o.reason=='body' for o in choices) or
                not 0<=s.t-w.stamp<=.13 or not 0<=s.seq-w.seq<=4 or
                not 25<=s.hp<=100 or s.air or abs(s.fz)>.06):
            return
        if self.squeeze_start:
            began,station,hp=self.squeeze_start
            if i-station>12:
                self.squeeze_start=None
            elif s.t-began>=3.5 or s.hp<hp-.25:
                return
        f=complex(s.fx,s.fy)
        close=[]
        for key,a in w.tracks.items():
            q=(a.pos-complex(s.x,s.y))/f
            v=a.velocity/f
            if abs(q)>25:
                continue
            if (key not in w.observed or a.police or a.pedestrian or
                    not 0<=s.t-a.stamp<=.13 or (a.heading/f).real<.995
                    or abs(v.imag)>.25 or not -.05<=v.real<=4):
                return
            if abs(q)<13:
                if (not a.ordinary_car or abs(s.planar-v.real)>3.5 or
                        not 2.04<=abs(q.imag)<=3.1 or abs(q.real)>7):
                    return
                close.append(q)
        if len(close)!=1:
            return
        # No new lane change under contact. Prefer straight or peeling
        # away. Evaluate the whole exit including both vehicle sweeps.
        for o in sorted(choices,key=lambda o:abs(o.curve.goal-e)):
            line=o.curve
            if (line.rejoin or abs(line.goal-e)>.85 or
                    (line.goal-e)*close[0].imag>.05 or o.reason!='body'):
                continue
            test=self.assess(s,i,e,line,bands,bodies,brush=True)
            if test.room>=14 and test.limit>=4:
                test.limit=min(3.,test.limit)
                test.reason='squeeze'
                choices.append(test)
                return

    def nudge(self,s,i,e,heading,bands,bodies,choices,best,terminal):
        """One bounded creep into a stopped bumper, never a push through traffic.

        The displaced pose only tests whether this could unlock a retreat and
        pass. No shifted observation is used by the controller or actual retreat.
        """
        active=getattr(self,'nudge_state',None)
        if not active and (not self.full_send or self.squeeze_start or
                           best.reason!='body' or s.planar>.14):
            return best
        from copy import copy
        from dataclasses import replace

        fallback=best
        if active:
            # Every positive renewal must requalify. A vanished target must
            # stop the car, not turn a creep command into normal acceleration.
            self.nudge_state=None
            fallback=replace(best,limit=0.,room=0.,reason='body')
        c,w,r=self.c,self.c.world,self.c.road
        p,f=complex(s.x,s.y),complex(s.fx,s.fy)
        if (terminal or not self.full_send or self.wide<1 or self.waiting or
                self.threats or self.tight_approach or self.retries>=2 or
                s.air or abs(s.fz)>.025 or s.planar>1.1 or s.speed<-.05 or
                s.gear<0 or not 0<s.dt<=.07 or
                not 25<=s.hp<=100 or abs(heading)>.025 or abs(e)>.75 or
                c.end-i<60 or not hasattr(r,'junction') or r.junction[i]<35 or
                max(map(abs,r.k[i:i+22]))>.004 or c.transient or
                any(abs(q-p)<22 for q,_,_ in c.hits.values()) or
                not 0<=s.t-w.stamp<=.13 or not 0<=s.seq-w.seq<=4 or
                not w.tracks or not choices or max(o.room for o in choices)>1.):
            return fallback
        # A distant receding civilian should not disable the contact exit.
        # Keep bystanders in both projected sweeps and in the final check.
        candidates=[(k,a) for k,a in w.tracks.items()
                    if a.pedestrian or a.police or not a.ordinary_car
                    or not self.remote_track(s,i,k,a)]
        if len(candidates)!=1:
            return fallback
        key,a=candidates[0]
        q=(a.pos-p)/f
        if (key not in w.observed or not a.ordinary_car or a.police or a.pedestrian
                or a.stamp!=w.stamp or a.still_s<2.2 or a.velocity or a.error>.04
                or abs(a.height-s.z)>.35 or abs(a.heading/f-1)>.025 or abs(a.turn_rate)>.02
                or not 4.65<=q.real<=5.6 or abs(q.imag)>1.85):
            return fallback
        side=1 if q.imag>0 else -1
        split=getattr(r,'split',{}).get(side)
        if ((split and split[i]<20) or
                any(i-4<=j<=i+20 for j in getattr(r,'opposing',{}).get(side,()))):
            return fallback
        # Bound the union of ego and target over the entire straight push
        # and a further 3 m of runout. No isolated island or missing row.
        y=((a.pos-r.p[i])/r.f[i]).imag
        for j,spans,age in bands:
            if j-i>16:
                break
            if age>.45 or not any(lo<=min(y,e)-1.55 and hi>=max(y,e)+1.55
                                and abs(z+.42-s.z)<.2 for lo,hi,z in spans):
                return fallback
        if active:
            began,origin,identity,pose,hp,seq=active
            if (key!=identity or abs(a.pos-pose)>.04 or s.hp<hp-.1 or
                    w.seq-seq not in (0,4) or not 0<=s.t-began<1.4 or abs(p-origin)>.65):
                return fallback
        else:
            if not c.reverse_support(s,0.) or q.real<5.1:
                return best
            # Never prefer contact if an ordinary retreat already works.
            actual=list(objects(c,s))
            if not contact(p,p-3*f,f,s.z,0,2,actual,2.85,1.4)[0]:
                return best
            # Nominal opening required after a short push. Test the same
            # production reverse and forward logic against a private copy.
            trial=copy(self)
            trial.c=copy(c)
            trial.c.crests=c.crests.copy()
            trial.c.world=copy(w)
            trial.c.world.tracks={**w.tracks,key:replace(a,pos=a.pos+1.5*f)}
            end=p+max(.25,q.real-4.8)*f
            shifted=list(objects(trial.c,s))
            if contact(end,end-3*f,f,s.z,0,2,shifted,2.85,1.4)[0]:
                return best
            exit_line=trial.successor(s,i,end,f,2.5,0.)
            if not exit_line or exit_line.reason!='range' or exit_line.room<22:
                return best
            began,origin,identity,pose,hp=s.t,p,key,a.pos,s.hp
        # Only the identified target is allowed to touch. Check the rest of
        # the road and all static returns, with no clearance discounts.
        static=copy(c)
        static.world=copy(w)
        static.world.tracks={k:b for k,b in w.tracks.items() if k!=key}
        env=nearby(r,i,bands[-1][0],list(objects(static,s)))
        path=self.assess(s,i,e,Curve(i,e,0.,e,14.,0.),bands,env)
        if path.room<14 or path.limit<1.:
            return fallback
        self.nudge_state=began,origin,identity,pose,hp,w.seq
        return replace(path,reason='squeeze',limit=.8)

    def arc_pass(self,s,i,e,bands,bodies,choices):
        """Authorize a left pass with two fresh, route-matched deck sweeps.

        Estimate time alongside in road coordinates. Never count lateral
        apparent motion on a bend as the lead leaving its lane. Keep the
        normal time-dependent collision and support tests for both legs.
        """
        r,w=self.c.road,self.c.world
        if (not self.full_send or self.wide<1 or self.waiting or self.threats
                or self.tight_approach or self.c.transient or not w.arc
                or w.arc[0]!=self.c.token or w.arc[2]-i<90
                or not 0<=s.t-w.stamp<=.15 or not 0<=s.seq-w.seq<=5
                or not -1.2<e<2.55 or not 5<=s.planar
                or not hasattr(r,'junction') or r.junction[i]<42
                or not hasattr(r,'deck') or self.c.end-i<105
                or not any(i-6<=j<=i+60 for j in getattr(r,'opposing',{}).get(1,()))):
            return
        leads=[]
        for key,a in w.tracks.items():
            if self.seated(s,key,a):
                continue
            if abs(a.pos-r.p[i])>94:
                continue
            j=min(range(max(0,i-20),min(self.c.end,i+100)+1,2),
                  key=lambda j:abs(a.pos-r.p[j]))
            f=r.f[j]
            q=(a.pos-r.p[j])/f
            d=j-i+q.real
            if d<-14 or d>88 or abs(a.height-r.deck[j]-.42)>2.5:
                continue
            v=a.velocity/f
            if (abs(q.imag)>8 and q.imag*v.imag>=0 or
                    q.imag< -3.5 and v.imag<.15):
                continue
            if key not in w.observed or not 0<=s.t-a.stamp<=.15 or a.police:
                return
            if a.pedestrian:
                # An unconfirmed moving NPC could be on foot.
                return
            if (abs(q.imag)>1.9 or (a.heading/f).real<.91 or
                    abs(v.imag)>1.55 or v.real<-.15 or abs(a.turn_rate)>.3):
                return
            if d<0 and v.real<s.planar and d<-8:
                continue
            leads.append((d+max(0.,v.real)*(s.t-a.stamp),max(0.,v.real)))
        if not leads:
            return
        leads.sort()
        gap,speed=leads[0]
        if not 12<gap<53:
            return
        from dataclasses import replace
        for o in choices:
            c=o.curve
            if (c.goal!=3.65 or c.rejoin or o.reason!='range' or o.room<42 or
                    o.limit<max(speed+4,s.planar-.5) or o.exposure>5.):
                continue
            v=min(o.limit,s.planar+4.)
            if v<=speed+3:
                continue
            # Include the acceleration deficit and the last vehicle
            # whose rear would otherwise overlap the merging footprint.
            lost=(v-s.planar)**2/(2*self.power) if v>s.planar else 0.
            change=max(14.,v*sqrt(5.78*c.goal/self.lateral))
            merge=max(c.start+c.length+c.delay-i,((gap+8+lost)*v/(v-speed))-lost)
            for d,u in leads[1:]:
                if d+u*merge/v>=merge+change+8:
                    continue
                if u>=v-3:
                    merge=float('inf')
                    break
                merge=max(merge,(d+8+lost)*v/(v-u)-lost)
            # With a single tracked parallel car, the start of a quintic
            # return still runs alongside the passing line. At 22% it has
            # shifted only 27 cm. Require eight metres of relative gain by
            # then and sweep the actual return, including that first part.
            # This is only a feasibility witness. The live tracker still
            # waits for observed rear clearance before steering back.
            if (len(leads)==1 and speed>=3 and v-speed>=5
                    and max(map(abs,r.k[i:i+80]))<.022):
                merge=max(c.start+c.length+c.delay-i,merge-.22*change)
            total=merge+change
            duration=(total+lost)/v
            # Full Send. Buy a swept passing corridor through the
            # lead, then choose the actual merge from rear observations.
            # This accepts the risk of braking in the passing lane.
            # Cover the first half of the swept return too. A fast
            # oncoming car must not reach our lane before we can vacate it.
            crossing=merge+.5*change
            if (self.sprint_car and w.gaps[1]>=2 and len(leads)==1 and speed>=2 and v>=speed+6
                    and o.room>=max(60,merge+5) and r.junction[i]>merge+8
                    and w.arc[2]-i>=crossing+25*((crossing+lost)/v+.4)+12
                    and max(map(abs,r.k[i:i+70]))<.022):
                self.outbound.add((s.seq,i,c))
                continue
            if (total+3>min(o.room,r.junction[i]) or duration>6 or
                    total+25*(duration+.3)+8>w.arc[2]-i):
                continue
            back=replace(c,merge=i+merge,rejoin=change)
            proof=self.assess(s,i,e,back,bands,bodies)
            if proof.room>=total+2 and proof.limit>=v-1 and proof.exposure<8:
                self.outbound.add((s.seq,i,c))

    def extend_flank(self,s,i,e,bands,bodies,feasible,best):
        """Refine a live pass between a blocked line and a clear outer line.

        When several leads share the lane, a rapid shift to the verge
        can cost more speed than following. Sweep one longer transition
        just inside that line. Keep every existing rear reservation.
        """
        from dataclasses import replace
        r,w=self.c.road,self.c.world
        if (best.reason!='body' or not self.sprint_car or not self.waiting
                or self.resume_pass or self.threats or self.tight_approach
                or self.c.transient or getattr(s,'air',True) or s.planar<6 or self.c.end-i<100
                or not 0<=s.t-w.stamp<.13 or not self.waiting.keys()<=w.observed
                or best.curve.rejoin or isinstance(best.curve,Centerline)
                or not 2.85<abs(best.curve.goal)<4 or best.curve.goal*e<=0 or abs(e)<2
                or not hasattr(r,'junction') or r.junction[i]<50):
            return best
        side=1 if e>0 else -1
        outer=next((o for o in feasible if o.reason=='range' and o.room>=max(65,best.room+15)
                    and o.curve.start==i and not o.curve.rejoin and not o.graze_m
                    and 4.4<=side*o.curve.goal<=4.7 and o.limit>=s.planar),None)
        if not outer:
            return best
        for key in self.waiting:
            a=w.tracks.get(key)
            if not a or a.police or a.pedestrian or a.stamp!=w.stamp:
                return best
        c=replace(outer.curve,goal=outer.curve.goal-side*.20,length=outer.curve.length*1.45)
        # A reservation waives the normal entry filter. Check the
        # extended transition and its return explicitly before widening.
        reach=c.delay+c.length
        turn=max(15.,s.planar*sqrt(5.78*abs(c.goal)/6.4))
        need=reach+turn+self.half+s.planar*self.lag
        mapped=getattr(r,'opposing',{}).get(side,())
        n=bisect_left(mapped,i-6)
        if (need>r.junction[i] or need>outer.room or self.split_room(s,i,c)<reach+8
                or n<len(mapped) and mapped[n]<=i+outer.room+6):
            return best
        o=self.assess(s,i,e,c,bands,bodies)
        if (o.reason=='range' and not o.graze_m and o.exposure<2 and o.age<.75
                and o.limit>=max(s.planar,best.limit) and o.cost<best.cost
                and o.room>=max(need,best.room+15,stopping(s.planar,0,self.lag,self.brake,self.power))):
            return o
        return best

    def open_flank(self,s,i,e,choices,best):
        """Rolling pass. Spend available road before the
        follower slows too far to reach the adjacent lane. The next scan
        owns the continuation, including a possible stop on the flank."""
        r,w=self.c.road,self.c.world
        if (not self.race_car or
                self.threats or self.waiting or self.resume_pass or self.c.transient
                or best.reason!='body' or abs(best.curve.goal)>2 or self.c.end-i<75
                or not hasattr(w,'stamp') or not 0<=s.t-w.stamp<.15 or not hasattr(r,'deck')):
            return best
        leads=[]
        for key,a in w.tracks.items():
            if abs(a.pos-r.p[i])>70 or self.seated(s,key,a):
                continue
            j=min(range(i,min(self.c.end,i+72)+1),key=lambda j:abs(a.pos-r.p[j]))
            q=(a.pos-r.p[j])/r.f[j]
            ahead=j-i+q.real
            if ahead<0 or abs(q.imag)>6 or abs(a.height-r.deck[j]-.42)>2:
                continue
            u=a.velocity/r.f[j]
            if (a.police or a.pedestrian or key not in w.observed
                    or u.real< -1 or not 0<=s.t-a.stamp<=.15):
                return best
            if (7<ahead<52 and abs(q.imag)<2 and (a.heading/r.f[j]).real>.85
                    and abs(u.imag)<1.5 and u.real>=-.2 and
                    (u.real+1<s.planar or self.full_send and u.real<6)):
                leads.append((ahead,key,u.real,q.imag))
        if not leads:
            return best
        ahead,key,v,y=min(leads)
        full=self.sprint_car
        options=[o for o in choices if not o.curve.rejoin and
                 2.85<abs(o.curve.goal)<5.2 and abs(o.curve.goal-y)>3.1
                 and o.cost<float('inf') and o.exposure<4 and o.limit>v+(3 if full else 5)
                 and (abs(e)<1.25 or o.curve.goal*e>0)
                 and o.room>=max(ahead+7,best.room+(5 if full else 10),
                                 stopping(s.planar,0,self.lag,self.brake,self.power))
                 and o.curve.start+o.curve.delay+o.curve.length<=i+o.room]
        if not full:
            options=[o for o in options if o.reason=='range' and o.room>=50
                     and self.return_reserved(s,i,0.,o.curve)]
        else:
            # The earlier experiment could also bypass the split veto
            # with only a short prefix. Keep a real route back available.
            options=[o for o in options if o.reason!='split' and
                     # A shorter time to the next queue is not an overtake.
                     # Prefer a free flank when accelerating into a gap.
                     (o.reason!='body' or o.limit>=best.limit or
                      best.room<=stopping(s.planar,0,self.lag,self.brake,self.power)+10) and
                     (self.return_reserved(s,i,0.,o.curve) or
                      self.rolling_space(s,i,o,ahead,v))]
        if not options:
            return best
        self.waiting[key]=i
        self.reservations[key]=w.tracks[key]
        return max(options,key=lambda o:o.limit+min(o.room,65)*.12-
                   .4*abs(o.curve.goal-e)-5*o.graze_m)

    def rolling_space(self,s,i,o,ahead,lead_speed):
        """Replace a generic time alongside with the actual closing budget."""
        r=self.c.road
        side=1 if o.curve.goal>0 else -1
        v=min(s.planar+4.,o.limit)
        if v<=lead_speed+3:
            return False
        lost=max(0.,v-s.planar)**2/(2*self.power)
        clear=max(o.curve.start+o.curve.delay+o.curve.length-i,
                  (ahead+8+lost)*v/(v-lead_speed)-lost)
        change=max(15.,v*sqrt(5.78*abs(o.curve.goal)/self.lateral))
        need=clear+change+v*self.lag+self.half
        exits=getattr(r,'split',{}).get(side)
        if (o.room<max(26.,clear+2) or self.split_room(s,i,o.curve)<clear
                or exits and exits[i]<need or self.c.end-i<need
                or hasattr(r,'junction') and r.junction[i]<need
                or any(abs(k)>.065 or k*o.curve.goal>.19 for k in r.k[i:i+int(need)+1])):
            return False
        opposed=getattr(r,'opposing',{}).get(side,())
        n=bisect_left(opposed,i-6)
        if n<len(opposed) and opposed[n]<i+need+6:
            # Only the road-aligned proof can certify opposing traffic.
            return (getattr(s,'seq',None),i,o.curve) in self.outbound
        return True

    def attack_flank(self,s,i,e,bands,bodies,choices,best):
        """Replace the generic time alongside on a winding split
        with a measured lead and a swept conditional return. Never drive
        the predicted merge: the lead owns a real rear reservation."""
        from dataclasses import replace
        r,w=self.c.road,self.c.world
        if (not self.sprint_car
                or self.waiting or self.threats or self.resume_pass or self.c.transient
                or self.tight_approach or abs(e)>1 or self.c.end-i<90
                or not 3<=s.planar<=10 or best.reason!='body'
                or abs(best.curve.goal)>2 or best.room>18
                or not hasattr(r,'deck') or not getattr(r,'split',{})
                or not 0<=s.t-w.stamp<=.15):
            return best
        leads=[]
        for key,a in w.tracks.items():
            if abs(a.pos-r.p[i])>32 or self.seated(s,key,a):
                continue
            if (key not in w.observed or a.police or a.pedestrian
                    or not 0<=s.t-a.stamp<=.15):
                return best
            j=min(range(i,i+31),key=lambda j:abs(a.pos-r.p[j]))
            q=(a.pos-r.p[j])/r.f[j]
            u=a.velocity/r.f[j]
            gap=j-i+q.real
            if gap< -8:
                continue
            if (not 8<gap<18 or abs(q.imag)>1.2 or abs(u.imag)>1.
                    or not 2<u.real<9 or (a.heading/r.f[j]).real<.94
                    or abs(a.height-r.deck[j]-.42)>1.):
                return best
            leads.append((key,gap,u.real))
        if len(leads)!=1:
            return best
        key,gap,speed=leads[0]
        for o in sorted(choices,key=lambda o:o.cost):
            c=o.curve
            if (o.reason not in ('split','edge') or c.rejoin or not 2.9<=abs(c.goal)<=4
                    or o.exposure>2 or o.age>.65 or o.room<32 or o.limit<speed+4
                    or not o.cost<float('inf') or o.limit<=best.limit+.5
                    or o.room<stopping(s.planar,0,self.lag,self.brake,self.power)):
                continue
            side=1 if c.goal>0 else -1
            exits=r.split.get(side)
            if not exits or exits[i]>140 or not hasattr(r,'opposing'):
                continue
            v=o.limit
            lost=max(0.,v-s.planar)**2/(2*self.power)
            change=max(16.,v*sqrt(5.78*abs(c.goal)/6.4))
            # As in arc_pass, allow the first 22% of a quintic while
            # alongside, then require a projected eight metres of gain.
            merge=max(c.start+c.delay+c.length-i,
                      (gap+8+lost)*v/(v-speed)-lost-.22*change)
            total=merge+change
            mapped=r.opposing.get(side,())
            n=bisect_left(mapped,i-6)
            if (merge>o.room or total+self.half>exits[i] or
                    (n<len(mapped) and mapped[n]<i+total+6)):
                continue
            proof=self.assess(s,i,e,replace(c,merge=i+merge,rejoin=change),bands,bodies)
            if (proof.reason=='range' and proof.room>=total+4 and proof.exposure<3
                    and proof.limit>=v-.1 and proof.cost<best.cost):
                self.waiting[key]=i
                self.reservations[key]=w.tracks[key]
                return o
        return best

    def seize_space(self,s,i,e,feasible):
        """Prefer a useful open lane over the comfort of following."""
        if (not self.full_send or self.wide<1 or self.threats or self.waiting
                or self.tight_approach or self.c.transient or self.c.end-i<90):
            return
        r,w=self.c.road,self.c.world
        if not hasattr(r,'deck') or not 0<=s.t-w.stamp<=.15:
            return
        center=[o for o in feasible if abs(o.curve.goal)<.5 and not o.curve.rejoin]
        if not center:
            return
        follow=min(center,key=lambda o:o.cost)
        if follow.reason!='body':
            return
        # A pole or pedestrian cannot authorize an opportunistic manoeuvre.
        lead=None
        for key in w.observed:
            a=w.tracks.get(key)
            if not a or a.pedestrian or a.police or not 0<=s.t-a.stamp<=.15:
                continue
            if abs(a.pos-r.p[i])>60:
                continue
            j=min(range(i,min(i+60,r.end)+1,2),key=lambda j:abs(a.pos-r.p[j]))
            q=(a.pos-r.p[j])/r.f[j]
            v=a.velocity/r.f[j]
            if (not 8<j-i+q.real<54 or abs(q.imag)>1.8 or
                    abs(a.height-r.deck[j]-.42)>1.5 or (a.heading/r.f[j]).real<.93
                    or abs(v.imag)>1.4 or not -.25<=v.real<max(12,s.planar+1)):
                continue
            if lead is None or j<lead[0]:
                lead=(j,v.real)
        if not lead:
            return
        old=self.best.curve if self.best else None
        clear=[]
        for o in feasible:
            c=o.curve
            if (o.reason!='range' or c.rejoin or abs(c.goal)<2.9 or o.exposure>4.
                    or o.room<max(48,follow.room+8,lead[0]-i+16)
                    or o.limit<max(min(s.planar,follow.limit)-.4,lead[1]+3)
                    or e*c.goal< -3 or not self.return_reserved(s,i,e,c)):
                continue
            # A deck-following pass already required two clear near-flank
            # scans. A chassis ray at a steep pitch cannot certify that
            # gap, and its absence must not veto the stronger proof.
            if (self.c.world.gaps[1 if c.goal>0 else -1]<1 and abs(e)<1.5
                    and (s.seq,i,c) not in self.outbound):
                continue
            clear.append(o)
        if clear:
            # Keep a validated corridor when its swept gain survives.
            def value(o):
                keep=old and old.goal*o.curve.goal>0 and abs(old.goal)>2.8
                return o.cost-(6 if keep else 0)
            feasible[:]=[min(clear,key=value)]

    def borrow_lane(self,s,i,e,bands,bodies,choices):
        """Certify a brief excursion, including a swept way back.

        The return is a feasibility check only. Observe the lead behind
        us before merging, as on a same-direction pass.
        """
        r,w=self.c.road,self.c.world
        if (not self.race or self.wide<1 or self.waiting or self.threats or
                self.c.transient or not getattr(r,'opposing',None) or
                not any(v>=2 for v in w.outbound.values()) or
                self.tight_approach or abs(e)>.8 or self.c.end-i<110 or
                not 8<=s.planar<=19 or not 0<=s.t-w.stamp<=.13 or
                not 0<=s.seq-w.seq<=4 or not hasattr(r,'junction') or
                r.junction[i]<95 or not hasattr(r,'deck') or
                max(map(abs,r.k[i:i+86]))>.004):
            return
        # No extrapolation around a bend, over a crest or across a fork.
        for j in range(i+4,i+86,4):
            q=(r.p[j]-w.origin)/w.forward
            if abs(q.imag)>.85 or abs(r.deck[j]+.42-w.altitude-q.real*w.pitch)>.45:
                return
        leads=[]
        for key,a in w.tracks.items():
            if self.seated(s,key,a):
                continue
            q=(a.pos-r.p[i])/r.f[i]
            if q.real < -14 and abs(a.velocity)<s.planar:
                continue
            v=a.velocity/r.f[i]
            if (key not in w.observed or a.police or a.pedestrian or
                    not 0<=s.t-a.stamp<=.13 or abs(a.height-s.z)>2 or
                    (a.heading/r.f[i]).real<.98 or abs(v.imag)>.45 or
                    abs(a.turn_rate)>.06 or abs(q.imag)+a.error>1.35 or
                    not 12<q.real<48 or not 0<=v.real<s.planar-4):
                return
            leads.append((q.real,v.real))
        if not leads:
            return
        from dataclasses import replace
        for o in choices:
            c=o.curve
            side=1 if c.goal>0 else -1
            stations=r.opposing.get(side,())
            if (w.outbound[side]<2 or not any(i-6<=j<i+70 for j in stations)
                    or abs(c.goal)!=3.65 or c.rejoin or o.reason!='range'
                    or o.exposure>(4. if self.full_send else .6) or o.limit<s.planar-.3):
                continue
            v=min(o.limit,s.planar)
            change=max(16.,1.82*s.planar)
            merge=max(c.start+c.length+c.delay-i,
                      max((q+9)*v/(v-u) for q,u in leads))
            total=merge+change
            # Reserve 25 m/s closing traffic beyond the last long ray.
            if (total+5>o.room or total+25*(total/v+.3)>185 or
                    total/v>(5. if self.full_send else 4.4)):
                continue
            back=replace(c,merge=i+merge,rejoin=change)
            proof=self.assess(s,i,e,back,bands,bodies)
            if proof.room>=total+3 and proof.limit>=v-.1 and proof.exposure<(10. if self.full_send else 1.):
                self.outbound.add((s.seq,i,c))

    def resume_choice(self,s,i,e,feasible):
        keys,side,until=self.resume_pass
        w,r=self.c.world,self.c.road
        if s.t>until or self.threats or self.tight_approach or e*side<.35:
            self.resume_pass=None
            return
        if not keys<=w.observed:
            return
        for key in keys:
            a=w.tracks[key]
            q=(a.pos-r.p[i])/r.f[i]
            if (a.pedestrian or a.police or not 0<=s.t-a.stamp<=.15 or
                    abs(a.height-s.z)>2 or (a.heading/r.f[i]).real<.90 or
                    not -8<=q.real<=32 or abs(q.imag)>2.35 or
                    abs((a.velocity/r.f[i]).imag)>1.2):
                return
        free=[o for o in feasible if o.curve.goal*side>2.8 and not o.curve.rejoin
              and o.reason=='range' and o.room>=55 and o.limit>=s.planar
              and self.return_reserved(s,i,0.,o.curve)]
        if free:
            self.resume_pass=None
            self.waiting.update(dict.fromkeys(keys,i))
            self.reservations.update((key,w.tracks[key]) for key in keys)
            feasible[:]=free

    def clear_straight(self,s,i,e,heading,last,choices):
        """Can a verified through line make the wide passing probes redundant?"""
        c=self.c
        r,w=c.road,c.world
        look=max(100,last-i)
        return (getattr(c,'full_send_car',False)
                and not (w.tracks or c.transient or c.crests or self.waiting or self.threats
                         or self.reservations or self.resume_pass)
                and (not self.best or (abs(self.best.curve.goal)<=1.65 and not self.best.curve.rejoin))
                and 0<=s.t-getattr(w,'stamp',-1)<=.15 and 0<=s.seq-w.seq<=4
                and abs(e)<2 and abs(heading)<.10 and c.end==r.end and r.end-i>look
                and c.ramp<i and c.ahead(s,i) and hasattr(r,'junction') and r.junction[i]>look
                and hasattr(r,'split') and all(d[i]>look for d in r.split.values())
                and max(map(abs,r.k[i+100:i+look+1]))<.006
                and sum(map(abs,r.k[i:i+look+1]))<.10
                and any(not o.curve.goal and o.reason=='range' for o in choices)
                and any(abs(o.curve.goal)<=1.65 and not o.curve.rejoin
                        and o.reason=='range' and o.width>=5.5 and o.exposure<.5
                        and o.cost<float('inf') and o.limit>=s.planar-.1
                        and o.room>=stopping(s.planar,0,self.lag,self.brake,self.power)+4
                        for o in choices))

    def plan(self,s,i,e,heading,yaw):
        self.outbound.clear()
        self.recheck_flank(s,i,e)
        turning=self.observe(s,i)
        if not self.waiting and not self.resume_pass:
            self.flank_side=0
            self.outer_tracks.clear()
        tracks=self.c.world.tracks
        self.civilian_weight=1.
        if (self.race and tracks and not self.threats and not self.c.hits and not self.c.transient
                and all(not a.pedestrian and not a.police and key in self.c.world.observed
                        and 0<=s.t-a.stamp<=.20 for key,a in tracks.items())):
            self.civilian_weight=.35 if self.cruise>29 else .6
        bands=self.c.sections(s,i,e,branches=True)
        if not bands:
            if i>=self.c.end and self.best:
                self.best.limit=0
                return self.best
            self.best=None
            return None
        self.c.grades(i,bands)
        bodies=nearby(self.c.road,i,bands[-1][0],list(objects(self.c,s)))
        choices=[]
        if self.merge_intent:
            inward=self.complete_return(s,i,e,heading,bands,bodies)
            if inward:
                self.commit(s,i,inward)
                return inward
        if self.waiting:
            verified=self.gap_return(s,i,e,heading,bands,bodies,turning)
            if verified:
                self.cleared.update(self.waiting)
                self.waiting.clear()
                self.flank_side=0
                self.reservations.clear()
                self.diverging.clear()
                self.commit(s,i,verified)
                return verified
        late=not self.flank_side and self.finish_behind(s,i,e)
        follow=late and not self.waiting and abs(e)<=2.55
        queued=self.queued_flanks(s,i,e)
        offsets=self.stopping_offsets(bands,self.wide+.10)
        site=None
        road=self.c.road
        self.tight_approach=(hasattr(road,'junction') and road.junction[i]<50
                            and max(map(abs,road.k[i:i+60]))>.05)
        if self.tight_approach and not self.waiting:
            offsets.extend((-.65,.65))
        bound=None
        prepare=None
        if road.end==self.c.end and road.end-i<=90:
            bound=getattr(road,'stop_bound',None) or getattr(road,'kerb_bound',None)
        if bound:
            # Start positioning before the braking zone. Leave room for
            # heading error at rest. Normal sweeps still own feasibility.
            side=((road.goal-road.p[-1])/road.f[-1]).imag
            reserve=.25 if getattr(road,'kerb_bound',None) else .10
            site=(bound-reserve)*(1 if side>0 else -1)
            if getattr(road,'kerb_bound',None):
                # A narrow verge can fit the vehicle inside the pin
                # disk without supporting a full metre of displacement.
                # Try intermediate, swept offsets before the brake zone.
                required=max(0.,abs(side)-4.)
                if required<abs(site):
                    offsets.extend(site*(required/abs(site)+u*(1-required/abs(site)))
                                   for u in (.32,.65))
            # A nearby strip midpoint can be just outside the one-metre
            # follow envelope. Keep the exact in-lane site first so
            # target deduplication cannot discard the feasible stop.
            offsets.insert(0,site)
            if (follow and self.sprint_car and getattr(road,'stop_bound',None)
                    and not (queued or self.threats or self.resume_pass)
                    and abs(e)<=bound and abs(heading)<.12 and road.end-i<=60):
                # A lead can temporarily block the pin. Leave the full
                # parking move gated, but offer an in-lane preparation.
                prepare=clamp(site,-1.,1.)
                offsets.append(prepare)
        if hasattr(road,'deck') and road.end==self.c.end and road.end-i<=24 and not bound:
            from terminal import approach_offset
            site=approach_offset(self.c,s.t)
            if site is not None:
                offsets.append(site)
        if (self.race_car and tracks and not self.waiting and
                not self.threats and not late and not follow and site is None
                and self.c.end-i>85 and bands[-1][0]-i>32):
            # Fit a pass to the measured outside edge, including a
            # traversable shoulder. The evaluator still sweeps the entire
            # transition and reserves the way back. Reject disconnected
            # strips even if there is room on the far side.
            spans=[(lo,hi) for j,intervals,_ in bands if 12<=j-i<=42
                   for lo,hi,_ in intervals if lo<=e-self.wide and hi>=e+self.wide]
            if spans:
                for side in (-1,1):
                    outer=min(hi if side==1 else -lo for lo,hi in spans)
                    y=outer-self.wide-.24
                    if 2.9<=y<=5.1 and min(abs(y-a) for a in (3.65,4.65))>.18:
                        offsets.append(side*y)
        release=getattr(self.c,'kerb_release',False)
        skip_pass=None
        for curve in self.targets(i,e,heading,s,yaw,offsets):
            # A short sensor horizon can cap speed below cruise even on a
            # straight. Always sweep centre and small offsets. Only omit
            # discretionary passes when these confirm room to stop.
            if self.full_send and abs(curve.goal)>2.8 and not curve.rejoin:
                if skip_pass is None:
                    skip_pass=(not (release or late or queued) and site is None
                               and self.clear_straight(s,i,e,heading,bands[-1][0],choices))
                if skip_pass:
                    continue
            if release and curve.goal<0 and curve.goal<=e+1:
                continue
            if queued and any(curve.goal*side>1 for side in queued):
                continue
            # Following a moving lead forbids overtaking. A terminal
            # offset can exceed 1 m without leaving the current lane.
            # Require the complete swept stop, never a partial pass.
            parking=follow and abs(curve.goal)>1
            if parking and (self.threats or not bound or abs(e)>bound or
                    not curve.parking_line(i,road.end,site,getattr(road,'stop_bound',None))):
                continue
            opt=self.assess(s,i,e,curve,bands,bodies)
            if parking and opt.reason!='goal':
                continue
            if site is not None and opt.reason=='goal':
                if bound:
                    if getattr(road,'kerb_bound',None):
                        # The goal of a new quintic may be metres beyond
                        # the stopped vehicle. Compare achievable offsets.
                        along=((road.goal-road.p[-1])/road.f[-1]).real
                        at_pin=curve.offset(road.end+along)
                        opt.cost+=24*abs(at_pin-site)+2*abs(curve.goal-site)
                    else:
                        opt.cost+=14*abs(curve.goal-site)+12*abs(curve.offset(road.end-2)-site)
                else:
                    opt.cost+=3*abs(curve.offset(road.end-2)-site)
            choices.append(opt)
            # This is a new body sweep, including live traffic. Defer only
            # discretionary shifts during established straight braking.
            # Leave the normal speed, collision and final steering gates in place.
            if (self.sprint_car and getattr(s,'dt',0)>=.060 and tracks
                    and not (self.c.hits or self.c.transient or self.c.crests or self.waiting
                             or self.resume_pass or self.reservations or self.flank_side
                             or self.threats or self.merge_intent or release or queued or late
                             or self.tight_approach) and site is None
                    and abs(e-curve.offset(i))<.25 and abs(heading)<.025
                    and defer_pass(s,opt,self.best,self.c.world,i,road)):
                break
            # A fresh actor-free scan can leave too little time to rank
            # optional lane changes. Keep all normal downstream vetoes and
            # use only the just-assessed trajectory. No command is reused.
            if (self.sprint_car and getattr(s,"dt",0)>=.05 and not tracks and not any(bodies.values()) and not self.c.transient
                    and not self.waiting and not self.resume_pass and not self.threats
                    and not self.merge_intent and not release and not queued and not late
                    and site is None and not self.tight_approach and not self.c.crests
                    and abs(e-curve.offset(i))<.45 and abs(heading)<.04
                    and defer_alternatives(s,opt,self.best,self.lag,self.brake,self.power)):
                break
            # A centred, unimpeded full-speed line already attains the
            # progress/speed bounds. Don't spend an input lease evaluating
            # two transition lengths on every flank with nothing to pass.
            if (not (self.full_send and tracks) and not curve.goal and abs(e)<.5 and opt.reason in ('range','goal')
                    and opt.exposure<.5 and opt.limit>=self.cruise-.1
                    and not self.waiting and not self.threats):
                break
        if release:
            # Occupied tyre support is permission only to creep back
            # inward. No passing, nudging or new kerb destinations.
            valid=[o for o in choices if o.cost<float('inf') and o.room>0
                   and self.return_reserved(s,i,e,o.curve)]
            if not valid:
                self.best=None
                return None
            best=min(valid,key=lambda o:o.cost)
            best.limit=min(best.limit,2.5)
            self.commit(s,i,best)
            return best
        if (self.civilian_weight<1 and self.wide>=1 and s.planar<1.5 and
                not self.waiting and abs(heading)<.05 and abs(e)<.75 and
                choices and all(o.room<1 for o in choices) and
                any(o.reason=='body' for o in choices)):
            # Recentring immediately swings the tail towards a parked
            # neighbour. First test a short straight departure, retaining
            # the current bearing while the rear quarter clears.
            straight=Curve(i,e,tan(heading),0.,16.,5.)
            release=self.assess(s,i,e,straight,bands,bodies)
            if release.room>=5:
                release.limit=min(release.limit,1.)
                choices.append(release)
        if (s.planar<.14 and choices and max(o.room for o in choices)<1 and
                any(o.reason=='edge' for o in choices) and not queued):
            choices.extend(self.realign(s,i,e,heading,bands,bodies))
        # An attractive offset can end at a divider immediately after
        # the obstruction. Test a complete way back before committing.
        # These are conditional continuations only. Actual steering holds
        # the outside line until rear confirmation or observed departure.
        if not self.waiting and abs(e)<2.5:
            from dataclasses import replace
            for side in (-1,1):
                flank=[o for o in choices if o.curve.goal*side>2.8]
                if not flank:
                    continue
                hold=min(flank,key=lambda o:o.cost)
                if hold.reason not in ('edge','bend','body','goal'):
                    continue
                curve=hold.curve
                length=max(16.,max(10.,s.planar)*sqrt(5.78*abs(curve.goal)/6.4))
                latest=i+hold.room-length
                first=max(i+8,curve.start+curve.length+curve.delay)
                if latest>=first:
                    candidate=replace(curve,merge=latest,rejoin=length)
                    test=self.assess(s,i,e,candidate,bands,bodies)
                    if test.room>hold.room+7 and test.room>latest-i+length:
                        hold.cost-=min(18,test.room-hold.room)
                        continue
                # A dead end inside the verified sensing horizon is not a
                # successful overtake. Keep the straight braking option.
                for option in flank:
                    option.cost+=max(0,min(38,68-option.room))
        if tracks and not late and site is None and not follow and not self.flank_side:
            self.force_gap(s,i,e,heading,bands,bodies,choices)
            self.leave_quarter(s,i,e,heading,bands,bodies,choices)
        allowed=[o for o in choices if o.cost<float('inf')]
        if not choices:
            self.best=None
            return None
        if not allowed:
            # A previous commitment can still own the steering path. Do
            # not invent a merge through a lost actor to reach the exit.
            for o in choices:
                o.limit=0.
        else:
            choices=allowed
        # When already inside stopping distance, avoid rewarding a longer
        # zigzag path to the very same blockage or destination.
        if tracks and not late and site is None:
            self.arc_pass(s,i,e,bands,bodies,choices)
            self.borrow_lane(s,i,e,bands,bodies,choices)
        preferred=[o for o in choices if self.return_reserved(s,i,e,o.curve)]
        feasible=[o for o in preferred if o.room>=stopping(s.planar,0,self.lag,self.brake,self.power)]
        # A speculative pass-and-return can score better than the open
        # lane even when its first leg points at the verge. After a stop
        # for missing support, settle the car before seeking extra width.
        if (getattr(self.c,"refine",False) and s.planar<5 and .5<abs(e)<1.5 and abs(heading)<.15
                and not (self.waiting or self.threats or tracks or self.c.hits or self.c.transient)
                and site is None and not self.tight_approach):
            centred=[o for o in feasible if o.curve.goal==0 and o.room>=14
                     and o.reason=='range' and o.limit>=5]
            if centred:
                feasible=centred
        # Only complete terminal sweeps pay the pin alignment cost above.
        # Don't let a cheaper truncated edge oscillate with a proven stop.
        if site is not None and self.c.end-i<=14 and feasible:
            if any(o.reason=='goal' for o in feasible):
                feasible=[o for o in feasible if o.reason!='edge']
        # Cars can consider a second moving lead while still displaced
        # from the first pass. Bikes retain their original entry gate.
        pass_style=self.cruise>29 or (self.cruise==29 and self.wide>=1)
        if self.resume_pass and not self.flank_side and not late and site is None and not self.waiting:
            self.resume_choice(s,i,e,feasible)
        if (self.race and pass_style and tracks and (abs(e)<1.5 or self.wide>=1) and not self.waiting
                and not self.flank_side and not self.resume_pass
                and not self.threats and not self.tight_approach
                and not self.c.transient and site is None and not late):
            self.seize_space(s,i,e,feasible)
            self.moving_pass(s,i,feasible)
            if self.full_send and len(tracks)>=2:
                gap=self.centerline(s,i,e,heading,yaw,bands,bodies)
                if gap and not any(o.reason=='range' and o.limit>gap[0].limit+1.
                                   and o.room>=65 for o in feasible):
                    option,key=gap
                    self.waiting[key]=i
                    self.reservations[key]=tracks[key]
                    feasible=[option]
        if (self.sprint_car and feasible and s.planar>=18 and site is None
                and not (late or self.threats or self.waiting or self.resume_pass or
                         self.flank_side or self.c.transient or self.c.hits)
                and self.c.end-i>120 and abs(heading)<.16
                and max(map(abs,road.k[i:i+100]))<.003
                and all(((a.pos+(s.t-a.stamp)*a.velocity-complex(s.x,s.y))/road.f[i]).real
                        < -6-a.error for a in tracks.values())):
            # At a diagonal to a straight, a ray can see farther into
            # the opposite verge than along the return. Don't turn that
            # extra range into another lane change after the last pass.
            # A blocked return or a slower one keeps the full lattice.
            steady=[o for o in feasible if o.reason=='range' and not o.curve.rejoin
                    and abs(o.curve.goal)<=max(.4,abs(e)+.25) and o.curve.goal*e>=0
                    and o.room>=65 and o.limit>=min(29.,s.planar-1)]
            if steady:
                feasible=steady
        best=min(feasible or preferred or choices,key=lambda o:o.cost)
        if prepare is not None and best.reason=='body' and feasible:
            # A body near the pin can mask the goal until it is too late
            # to position the car. Stay within the measured stopping envelope.
            # Only compare already feasible, fully in-lane paths. Require
            # the entire shift to end before the obstruction. This does
            # not release a lead, lift a speed cap or certify the stop.
            aligned=[o for o in feasible if o.reason=='body' and o.cost<float('inf')
                     and o.room+self.half>=best.room and o.limit>=min(best.limit,s.planar)
                     and o.curve.start+o.curve.delay+o.curve.length<=i+o.room
                     and o.curve.parking_line(i,road.end,prepare,bound)]
            if aligned:
                best=min(aligned,key=lambda o:o.cost)
        if self.waiting and self.full_send and feasible:
            best=self.extend_flank(s,i,e,bands,bodies,feasible,best)
        if self.race_car and tracks and not late and site is None and not self.flank_side:
            best=self.attack_flank(s,i,e,bands,bodies,choices,best)
            best=self.open_flank(s,i,e,choices,best)
        best=self.nudge(s,i,e,heading,bands,bodies,choices,best,late or site is not None)
        if best.reason=='squeeze' and not self.squeeze_start:
            self.squeeze_start=s.t,i,s.hp
        if best.reason=='body' and best.room<30 and abs(best.curve.goal)<=2 and s.planar>=3.6:
            for ped in self.crowded_fork(s,i):
                flank=[o for o in choices if abs(o.curve.goal)>2.8 and o.curve.goal*ped.imag>0]
                if flank and all(o.reason=='body' and o.room<=ped.real+3 for o in flank):
                    best.limit=min(best.limit,speed_limit(best.room,.20,self.brake,self.power,self.lag))
                    break
        self.reserve_return(s,i,bands,best)
        if self.pinched_restart(s,i,e,bands,best):
            # Preserve the request for finer ground when a traffic veto
            # masks the edge that actually stopped this trajectory.
            if self.c.full_send_car and best.reason=='edge' and best.room<5:
                self.c.refine=True
                self.c.pinched=i
            best.limit=0.
            # An empty stretch of road can pinch against a divider too.
            # Keep its edge label and obtain the same measured return.
            if self.c.world.tracks:
                best.reason='body'
        # A new section can invalidate a pass before we leave the
        # original lane. Carry approach braking room during initial
        # displacement. This extra cap cannot lift an existing stop.
        if self.c.hits and abs(best.curve.goal)>2.8 and abs(e)<.9:
            for q,_,z in self.c.hits.values():
                delta=(q-road.p[i])/road.f[i]
                if abs(z-s.z)<2 and 3<delta.real<38 and abs(delta.imag)<1.45:
                    approach=speed_limit(delta.real-3.,0,self.brake,self.power,self.lag)
                    best.limit=min(best.limit,max(9.,approach))
        if self.tight_approach:
            best.limit=min(best.limit,self.merging_limit(s,i))
        # When a second moving lead comes into view during an overtake,
        # keep braking room for a verified return behind that vehicle.
        # Never erase a reservation or force the lateral merge.
        if late and not follow and abs(best.curve.goal)>2.8:
            room=self.c.end-i-24
            best.limit=min(best.limit,speed_limit(max(0.,room),0,self.brake,self.power,self.lag))
        self.commit(s,i,best)
        return best
