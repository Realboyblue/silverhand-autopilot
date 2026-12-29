"""Short-horizon traffic for the isolated car experiment. Metres, left positive."""
from sweep import collision,travel
from dataclasses import dataclass, replace
import math
from drive import FRAME
from path import clamp


def blend(u):
    u=clamp(u,0,1)
    return u**3*(10+u*(6*u-15))


@dataclass
class Actor:
    pos: complex
    velocity: complex
    heading: complex
    height: float
    police: bool
    stamp: float
    error: float
    pedestrian: bool = False
    pursuing: bool = False
    turn_rate: float = 0.
    still_s: float = 0.
    ordinary_car: bool = False
    mounted: bool = False


class World:
    def __init__(self):
        self.seq=-1
        self.tracks={}
        self.invalid={-1:-1,1:-1}
        self.gaps={-1:0,1:0}
        self.outbound={-1:0,1:0}
        self.arc=None

    def refresh(self,s,raw=None):
        a=(FRAME.with_name('world').read_text() if raw is None else raw).split()
        gap=['0','0']
        if len(a)>=26 and a[-3]=='gap':
            gap=a[-2:]
            a=a[:-3]
        if len(a)<23 or (len(a)-23)%10 or not 0<=s.seq-int(a[0])<=6:
            raise ValueError("world")
        if self.seq==int(a[0]):
            if not 0<=s.t-getattr(self,'stamp',-1.)<=.15:
                for actor in self.tracks.values():
                    actor.mounted=False
            return False
        t,x,y,z,fx,fy,fz=map(float,a[1:8])
        previous_stamp=getattr(self,'stamp',None)
        frames=int(a[0])-self.seq
        chain=(self.seq>=0 and 0<t-previous_stamp<=.21 and
               (frames==4 or (frames==3 and getattr(self,'full_send_car',False)
                 and ((s.planar>=18 and t-previous_stamp>=.135) or
                      (s.planar<3 and t-previous_stamp>=.15)))))
        for side,value in zip((-1,1),gap):
            if side==1:
                old,self.arc=self.arc,None
                # R sweeps follow measured ground, unlike the flat chassis
                # rays. The observer verifies all three strips on steep
                # grades. Never interpret this as flat-lane clearance.
                if value.startswith('R') and len(value)<=16 and abs(fz)<.29:
                    token,_,end=value[1:].partition(':')
                    if token.isdecimal() and end.isdecimal() and 0<int(end)<22000:
                        paired=chain and old and old[0]==int(token)
                        self.arc=(int(token),int(end),min(old[1],int(end)) if paired else 0)
                        value='1'
            clear=value in ('1','2') and abs(fz)<.07
            self.outbound[side]=(1+(self.outbound[side] if chain else 0)) if value=='2' and abs(fz)<.02 else 0
            self.gaps[side]=(1+(self.gaps[side] if chain else 0)) if clear else 0
        self.seq=int(a[0])
        self.origin=complex(x,y)
        self.forward=complex(fx,fy)
        self.altitude=z
        self.pitch=fz
        self.stamp=t
        self.strips=list(map(float,a[8:23]))
        for side in (-1,1):
            if not self.strip_ok(side):
                self.invalid[side]=s.t
        self.now=s.t
        self.observed=set()
        for j in range(23,len(a),10):
            key=a[j]
            self.observed.add(key)
            px,py,h,vx,vy,vz,bx,by,unit=map(float,a[j+1:j+10])
            pos=complex(px,py)
            velocity=complex(vx,vy)
            old=self.tracks.get(key)
            err=.2
            turn=0.
            still=0.
            if old and .05<t-old.stamp<.32:
                measured=(pos-old.pos)/(t-old.stamp)
                if (chain and old.stamp==previous_stamp and unit in (0,4) and
                        not old.police and not old.pedestrian and
                        not velocity and not old.velocity and abs(measured)<.02 and
                        abs(complex(bx,by)-old.heading)<.005):
                    still=old.still_s+t-old.stamp
                if abs(old.heading)>.8 and abs(complex(bx,by))>.8 and abs(measured-velocity)<4:
                    axis=complex(bx,by)/old.heading
                    rate=math.atan2(axis.imag,axis.real)/(t-old.stamp)
                    if abs(rate)<1.45:
                        turn=.75*rate+.25*old.turn_rate
                err=min(2,abs(measured-old.velocity)*(t-old.stamp))
                if abs(measured)<65:
                    # Position updates on NPCs can lag a frame and then catch
                    # up. Limit their influence on a live physics velocity.
                    residual=measured-velocity
                    if abs(velocity)<.7:
                        velocity+=.85*residual
                    elif abs(residual)>0:
                        velocity+=min(.22,.45/abs(residual))*residual
            self.tracks[key]=Actor(pos,velocity,complex(bx,by),h,unit in (1,3),t,err,
                                   unit in (2,5),unit==3,turn,still,unit==4,unit==5)
        self.tracks={k:v for k,v in self.tracks.items() if 0<=s.t-v.stamp<.45}
        # Kind 5 is direct engine evidence, never inferred from position.
        # Missing or incompatible parent rows veto it, including when the
        # old track is still retained for conservative collision checks.
        for key,npc in self.tracks.items():
            if npc.mounted:
                npc.mounted=(key in self.observed and s.t-t<=.15 and any(
                    (car.ordinary_car or (not car.police and not car.pedestrian and
                     abs(car.velocity-npc.velocity)<1.)) and identity in self.observed and
                    abs(car.height-npc.height)<=1.8 and .9<abs(car.heading)**2<1.1 and
                    abs((q:=(npc.pos-car.pos)*car.heading.conjugate()).real)<=2.35 and
                    abs(q.imag)<=1.16 for identity,car in self.tracks.items()))
        return True

    def supported(self,side):
        return self.now-self.invalid[side]>.35 and self.strip_ok(side)

    def ramp_entry(self,s):
        # west2 lifted off where the flat intersection meets the ramp.
        # Look for a grade change, not merely a high pitch on a steady climb.
        a,b=self.strips[2],self.strips[7]
        if min(a,b)<-900 or abs(a-(s.z-.42))>2.3:
            return False
        grade=(b-a)/14
        return .095<=grade<=.26 and grade-s.fz>.075

    def strip_ok(self,side):
        # Require two wheel tracks on the same surface as the centre.
        for j in range(2,15,5):
            c,b,a=[self.strips[j+k*side] for k in range(3)]
            if min(a,b,c)<-900 or abs(a-b)>.13 or abs(b-c)>.13 or abs(a-2*b+c)>.11:
                return False
        return True

    def project(self,s,road,i):
        o,f=road.p[i],road.f[i]
        actors=[]
        self.keys=[]
        along_ego=((complex(s.x,s.y)-o)/f).real
        for key,a in self.tracks.items():
            age=s.t-a.stamp
            rel=(a.pos+age*a.velocity-o)/f-along_ego
            angle=a.heading/f
            if abs(a.height-s.z-rel.real*s.fz)>3.4:
                continue
            along,across=abs(angle.real),abs(angle.imag)
            self.keys.append(key)
            actors.append((rel,a.velocity/f,2.7*along+1.15*across,
                           1.15*along+2.7*across,a.error+age*1.5))
        return actors


@dataclass
class Pass:
    start: int
    shift: float
    length: float
    merge: float

    def offset(self,station):
        return self.shift*(blend((station-self.start)/self.length)-blend((station-self.merge)/self.length))

    def safe(self,actors,i,v,tracking=0):
        duration=(self.merge+self.length-i)/v
        return all(collision(self,a,i,v,duration,tracking=tracking) is None for a in actors)


def select(s,road,i,world,actors,scan,limit):
    v=max(11,s.planar)
    if v>19 or abs(s.fz)>.12:
        return
    queue=[]
    for p,w,l,b,err in actors:
        if p.real>0 and abs(p.imag)<b+1.25 and abs(w.imag)<1 and -.8<w.real<v-3:
            queue.append((p.real,(p.real+l+6)*v/(v-w.real)))
    if not queue:
        return
    queue.sort()
    d,until=queue[0]
    if d>55 or d<20:
        return
    for front,end in queue[1:]:
        if front>until+34:
            break
        until=max(until,end)
    best=None
    for side in (-1,1):
        if not world.supported(side):
            continue
        edge=10 if side==-1 else 13
        if min(scan[edge+1:edge+3]+scan[edge+7:edge+9])<min(47,until):
            continue
        for width in (2.85,3.55,4.15):
            budget=7-v*v*max(map(abs,road.k[i:min(limit,i+50)]))
            if budget<3:
                continue
            length=max(22,v*math.sqrt(5.78*width/budget))
            candidate=Pass(i,side*width,length,i+until)
            finish=math.ceil(candidate.merge+length)
            if finish>=limit-6 or max(map(abs,road.k[i:finish]))>.009:
                continue
            if not candidate.safe(actors,i,v):
                continue
            score=width+.5*(side>0)
            if best is None or score<best[0]:
                best=(score,candidate)
    if best:
        return best[1]


def following_gap(actors,scan,speed):
    """Only credit a moving car's braking distance on a matching vehicle ray."""
    rigid=min(scan[2:4]+scan[5:7]+scan[8:10])
    beam=min(scan[1],scan[4],scan[7])
    closest=100
    lead=0
    alongside=100
    for p,w,l,b,err in actors:
        if not 0<p.real<55:
            continue
        dt=clamp(p.real/max(3,speed-w.real),.1,1.3)
        y=p.imag+w.imag*dt
        if p.imag*y>0 and min(abs(p.imag),abs(y))>1.25+b+err:
            continue
        # An overtaker has crossed our axle but is pulling away on both
        # axes (east1). Lift briefly. Keep all physical beam constraints.
        if (p.real<l+3 and w.real>speed+1 and p.imag*w.imag>0
                and abs(p.imag)>b+1.05 and abs(p.imag+.35*w.imag)>b+1.25+err):
            alongside=6+.42*speed+max(0,speed-.6)**2/12
            continue
        d=p.real-l
        if d<closest:
            closest=d
            # Replace the abrupt one-metre residual cutoff with a
            # continuous speed reserve, while discounting a turning lead.
            lead=max(0,w.real-err)*clamp(2-abs(w.imag)*1.5,0,1)
    rigid=min(rigid,alongside)
    if closest==100 or beam<closest-1.4:
        return min(rigid,beam),0
    d=min(beam,closest)
    limit=d+min(18,lead**2/18)
    if lead>2:
        approach=lead+.16*(d-7-.7*speed)
        limit=min(limit,6+.42*speed+max(0,approach)**2/12)
    # A second, unmatched obstruction still limits the available space.
    if beam>closest+2.5:
        limit=min(limit,beam)
    return min(rigid,limit),lead


class Traffic:
    def __init__(self):
        self.world=World()
        self.plan=None
        self.actors=[]
        self.lead=0
        self.pending=set()
        self.decision=''
        self.braking=False
        self.yielded=False
        self.ramp_until=-1

    def hold(self,road,i,end,v,tracking):
        # Never leave an unsafe merge in the steering preview while
        # braking. Even on a missed observation keep the outside target.
        plan=self.plan
        stop=.42+v/6
        runway=travel(stop,v,6)
        later=replace(plan,merge=max(plan.merge,i+max(12,runway+4)))
        self.plan=later
        finish=math.ceil(later.merge+later.length)
        if (finish>=end-4 or max(map(abs,road.k[i:finish]),default=1)>.009
                or any(collision(later,a,i,v,stop,tracking=tracking,decel=6)
                       is not None for a in self.actors)):
            self.decision='brake'
            self.braking=True
            return False
        self.decision='extend'
        return True

    def check_rear(self,i):
        # A vanished vehicle is not proof that its nose is behind us.
        # Only release a tracked overtake on a new observation.
        for key,(p,w,l,b,err) in zip(self.world.keys,self.actors):
            if key not in self.world.observed:
                continue
            if p.real+l+err < -5:
                self.pending.discard(key)
            elif 0<p.real<self.plan.merge-i and abs(p.imag)<b+1.25 and abs(w.imag)<1:
                self.pending.add(key)

    def observe_departures(self,s):
        # A pass can fail because its target pulls away (west2b). This
        # is a return behind it, never evidence that it was overtaken.
        for key,(p,w,l,b,err) in zip(self.world.keys,self.actors):
            if (key in self.pending and key in self.world.observed
                    and w.real>s.planar+1 and abs(w.imag)<1.2
                    and p.real-l-err>self.plan.length+5):
                self.pending.remove(key)
                self.yielded=True

    def update(self,s,road,i,scan,end):
        self.decision=''
        fresh=self.world.refresh(s)
        if fresh and self.world.ramp_entry(s):
            self.ramp_until=i+16
        self.actors=self.world.project(s,road,i)
        if self.plan and not self.braking and i>self.plan.merge+self.plan.length:
            self.plan=None
            self.pending.clear()
            self.yielded=False
        if fresh and not self.plan and end-i>45:
            self.plan=select(s,road,i,self.world,self.actors,scan,end)
        gap=min(scan[1:10])
        plan=self.plan
        self.lead=0
        if not plan:
            gap,self.lead=following_gap(self.actors,scan,s.planar)
            return gap
        # Never erase a ray unless it belongs to a tracked car in the
        # reference lane. The alternate corridor still has its own sweep.
        for n in (1,4,7):
            distance=scan[n]
            if distance==gap and any(abs(p.real-l-distance)<2 and abs(p.imag)<b+1.5
                                     for p,w,l,b,err in self.actors):
                scan[n]=100
        gap=min(scan[1:10])
        v=max(9,s.planar)
        actual=((complex(s.x,s.y)-road.p[i])/road.f[i]).imag
        tracking=actual-plan.offset(i)
        if abs(tracking)>1.6:
            return 0
        if fresh and i<=plan.merge:
            self.check_rear(i)
        side=-1 if plan.shift>0 else 1
        if self.braking:
            # Extending the hold moves the next decision point. That alone
            # cannot release a brake, even when all forward rays are empty.
            early=replace(plan,merge=i)
            if fresh:
                self.observe_departures(s)
            closing=any(-l-6-2*max(0,w.real-s.planar)<p.real<0 and
                        abs(p.imag)<b+1.5+err for p,w,l,b,err in self.actors)
            if (not fresh or self.pending or closing or not self.world.supported(side)
                    or i<plan.start+plan.length or i+plan.length>=end-4
                    or abs(tracking)>.6 or not early.safe(self.actors,i,v,tracking)
                    or not early.safe(self.actors,i,max(v,14),tracking)
                    or max(map(abs,road.k[i:math.ceil(i+plan.length)]))>.009):
                self.decision='brake'
                return 0
            self.braking=False
            self.decision='follow' if self.yielded else 'return'
            self.plan=plan=early
        # Hold until a positive rear margin is observed. Once lateral
        # return starts, never jump the target back to the outside lane.
        if i<=plan.merge and i+max(12,v*1.1)>=plan.merge:
            obstructed=any(-l-5<p.real<plan.length+5 and abs(p.imag)<b+1.3 and
                           w.real<v+4 for p,w,l,b,err in self.actors)
            if (obstructed or self.pending or not self.world.supported(side)
                    or not plan.safe(self.actors,i,v,tracking)):
                if not self.hold(road,i,end,s.planar,tracking):
                    return 0
                plan=self.plan
        if fresh and i<plan.merge and i>plan.start+plan.length:
            # If traffic cuts into the passing lane, only shorten the hold
            # when a complete return is both supported and clear.
            early=replace(plan,merge=i)
            if any(collision(plan,a,i,v,1.7,tracking=tracking) is not None for a in self.actors):
                if (not self.pending and abs(tracking)<.6 and self.world.supported(side)
                        and early.safe(self.actors,i,v,tracking)):
                    self.plan=plan=early
                    self.decision='return'
                elif not self.hold(road,i,end,s.planar,tracking):
                    return 0
                else:
                    plan=self.plan
        # Do not brake for a hypothetical return while the observed
        # queue still requires a hold. Keep sweeping the passing lane.
        corridor=replace(plan,merge=math.inf) if self.pending and i<plan.merge else plan
        for a in self.actors:
            t=collision(corridor,a,i,v,2.2,tracking=tracking)
            if t is not None:
                p,w,l,b,err=a
                if p.real>0:
                    gap=min(gap,max(0,p.real-l+min(0,w.real)*t))
                elif p.real>-l-3:
                    gap=0
        return gap
