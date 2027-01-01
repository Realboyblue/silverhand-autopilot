"""Independent control of the selected local trajectory. No input ownership here."""
from cmath import phase
from collections import deque
import math
import time
from corridor import Corridor, speed_limit, stopping
from drive import Stop
from lattice import Planner, closing_limit, contact, objects, reverse_pose
from path import clamp
from manoeuvres import recovery as flat_steer
from transport import NEUTRAL_AFTER, LEASE_LIMIT


def street_trim(v,k,nominal):
    """Small Hoon Street curvature corrections in ordinary driving only."""
    # Invert the RC1 pad shaping and rack instead of the stock .36 stick
    # floor. Rejoin the original command continuously as demand increases.
    blend=min(1.,(v-7)/5,(.022-abs(k))/.014)
    if blend<=0 or abs(k)<=.00010:
        return nominal
    rack=.675/(1+.0074*(1-.12*clamp((30-v)/10,0.,1.))*v*v)
    load=min(1.,math.atan(2.70*abs(k))/rack)
    axis=(math.sqrt(.68**2+1.28*load)-.68)/.64
    stick=-math.copysign(min(abs(nominal) or .36,.13+.87*axis),k)
    return nominal+blend*(stick-nominal)


def street_budget(profile,s,slip,heading,error,world):
    # Private Hoon trial. Keep below the 8 m/s² combined planning bound.
    if (profile and profile.hoon and not profile.bike and profile.cruise in (29,37)
            and s.assist==6 and s.mass==1800 and not s.air and s.gear>=1
            and abs(s.fz)<.05 and abs(slip)<.075 and abs(heading)<.16
            and abs(error)<.55 and not world.tracks and 0<=s.t-world.stamp<.15):
        return 7.75 if profile.cruise==37 else 7.1


def corner_launch(demand,bend,heading,gap,speed):
    """Limit an out-of-line restart with only a short clear arc ahead."""
    if bend>.5 and abs(heading)>.25 and gap<10 and speed<7:
        return min(demand,.45)
    return demand


def catch_upset(p,s,previous,slip,error,desired):
    """Catch an uncommanded rotating tail after a vertical impact."""
    active=p.upset
    p.upset=None
    w=p.c.world
    if (not previous or s.seq!=previous.seq+1 or (s.car,s.epoch)!=(previous.car,previous.epoch)
            or not 0<s.t-previous.t<=.06 or not 0<s.dt<=.06
            or s.air or previous.air or s.gear<1 or previous.gear<1 or s.mass!=1800
            or previous.planar<8 or min(previous.speed,s.speed)<10
            or abs(error)>=1.1 or not .06<=abs(slip)<=.42 or p.yaw*slip<=0 or abs(p.yaw)<.18
            or p.hold_station is not None or p.planner.threats or p.c.transient
            or p.planner.best.reason not in ('range','goal')
            or not 0<=s.t-w.stamp<.16 or not 0<=s.seq-w.seq<=4 or not 0<=s.t-p.plan_time<.18):
        return desired
    dt=s.t-previous.t
    before=phase(complex(previous.fx,previous.fy)/complex(previous.vx,previous.vy))
    growth=(abs(slip)-abs(before))/dt
    if before*slip<=0 or growth<=.15:
        return desired
    if active and active[0]==previous.seq and active[1]>s.t and active[2]*slip>0:
        until=active[1]
    elif s.vz>.8 and s.vz-previous.vz>6*dt and growth>.45:
        until=s.t+.5
    else:
        return desired
    p.upset=s.seq,until,slip
    # Lead the delayed steering by one wheel response time. Keep any
    # stronger corrective command and the normal slew and braking limits.
    floor=min(.72,.34+.95*(abs(slip)+.115*min(1.,growth)))
    side=math.copysign(1.,slip)
    return side*max(side*desired,floor)


def swept_lead(s,planner,curve,key,a,i,gap,p,f):
    """A straight-line limit is redundant only on an established bypass.

    Keep the limit if a lead braking now could stop before we move across.
    All bodies remain in the planner's time-indexed sweep.
    """
    w,r=planner.c.world,planner.c.road
    if (key not in planner.waiting or key not in w.observed or a.police or
            a.pedestrian or a.stamp!=w.stamp or not 0<=s.t-a.stamp<.14 or
            (a.heading/f).real<.90 or abs(getattr(a,'turn_rate',0.))>.16):
        return False
    u=a.velocity/f
    q=(a.pos-p)/f+(s.t-a.stamp)*u
    if u.real<1 or abs(u.imag)>.85 or not 0<q.real<gap-5:
        return False
    at=i+int(min(gap-4,max(0.,q.real-5.7-a.error+u.real**2/18)))
    if at>=len(r.p):
        return False
    side=1 if curve.goal>0 else -1
    y=((r.p[at]+1j*curve.offset(at)*r.f[at]-p)/f).imag
    return (y-q.imag)*side>2.4+min(.5,a.error)+max(0.,u.imag*side)*.5


def pedal_request(speed,v,pitch,full_send,reason):
    """Drive hard up to the current braking or grip boundary."""
    headroom=speed-v
    if full_send and reason in ('range','goal') and speed>=9:
        # Allow one more control interval for power to unwind. Preserve
        # negative demand. Emergency braking is applied separately.
        if headroom>=.7:
            return 1.
        if headroom>0:
            return clamp(.1+.8*pitch+1.3*headroom,0,1)
    return clamp(.34*headroom+.1+.8*pitch,-1,1)


def power_traffic_clear(planner,s,p,f):
    """Only observed traffic receding behind the car can be disregarded.

    Keep the full timed body sweep. A passing, crossing, untyped or hidden
    actor must still suppress the extra impulse.
    """
    w=planner.c.world
    if not w.tracks:
        return True
    if not .99<=abs(f)<=1.01 or s.assist!=5 or not 0<=s.t-w.stamp<.115 or not 0<=s.seq-w.seq<=4:
        return False
    for key,a in w.tracks.items():
        if (not getattr(a,'ordinary_car',False) or a.pedestrian or a.police or a.pursuing
                or a.stamp!=w.stamp or key not in w.observed or a.error>.35
                or abs(a.turn_rate)>.08 or (a.heading/f).real<.95):
            return False
        u=a.velocity/f
        if not (0<=u.real<s.planar-1 and abs(u.imag)<1
                and ((a.pos-p)/f).real+u.real*(s.t-a.stamp)<-12-a.error):
            return False
    return True


def power_corridor(hits, position, forward, reason, remaining, gap):
    # The lattice already reduced gap for bends, obstacles and stopping.
    # An old return completely behind the rear axle must not veto a clear
    # forward sweep. Retain every hit for reversing and future decisions.
    if (reason not in ('range','goal') or not math.isfinite(remaining)
            or not math.isfinite(gap) or not .85<=abs(forward)<=1.15
            or not all(((q-position)/forward).real< -5 for q,_,_ in hits.values())):
        return 0.
    return min(remaining,gap)


def powered_stop(s,lag,brake):
    return 8+stopping(s.planar+2.35,.085,max(.27,lag),min(6.,brake),12.)


def power_room(s, speed, gap, lag, brake):
    """Reserve a full delayed stop with added acceleration, never extra grip."""
    if s.assist==5:
        # Even at maximum runway thrust a single clearance can add at
        # most 2.35 m/s. Reserve that step plus native pull until braking.
        return (not s.air and s.gear>=1 and s.gas>=.98 and not s.brake
                and 3<=s.planar and s.planar+5<speed and .01<=s.dt<=.055
                and abs(s.fz)<.06 and math.isfinite(gap) and math.isfinite(speed)
                and gap>powered_stop(s,lag,brake))
    return (s.assist==4 and not s.air and s.gear>=3 and s.gas>=.98 and not s.brake
            and 19<=s.planar and s.planar+4<speed and .01<=s.dt<=.055
            and abs(s.fz)<.06 and math.isfinite(gap) and math.isfinite(speed)
            and gap>8+stopping(s.planar,.085,max(.27,lag),min(6.,brake),16.))


def clear_power_lane(driver,s,i,position,forward,error,lateral,speed,gap):
    """Can the selected, measured braking line clear every static return?

    The ordinary lattice has already swept this option against all bodies.
    Keep those hits intact. A distant outer fan hit can be several metres
    outside that line while the straight-ahead curtain is still clear.
    """
    c,planner=driver.c,driver.planner
    option=planner.best
    left=driver.end-i
    if not power_room(s,speed,min(left,gap),planner.lag,planner.brake):
        return False
    if not power_traffic_clear(planner,s,position,forward):
        return False
    if power_corridor(c.hits,position,forward,option.reason,left,gap)>0:
        return True
    curve=option.curve
    # At lower speeds a complete short survey can already cover the
    # powered stop. A partial long survey never earns extended sight.
    short=s.planar<23 and option.width>=6 and powered_stop(s,planner.lag,planner.brake)<80
    if (s.assist!=5 or not planner.sprint_car or not (short or c.long_range and s.planar>=28)
            or not c.rows or not hasattr(c.road,'deck') or not 0<len(c.hits)<=6
            or c.transient or c.crests or planner.threats
            or planner.waiting or planner.resume_pass or planner.reservations
            or not 0<=s.t-driver.plan_time<.115 or not 0<=s.t-c.world.stamp<.115
            or not 0<=s.seq-c.world.seq<=4 or not .99<=abs(forward)<=1.01
            or option.reason not in ('range','goal') or not math.isfinite(gap)
            or option.graze_m or option.width<5 or not math.isfinite(option.cost)
            or not 0<=option.age<=.72 or curve.rejoin
            or abs(error)>.35 or abs(lateral)>.45 or abs(curve.offset(i)-curve.goal)>.15):
        return False
    needed=powered_stop(s,planner.lag,planner.brake)
    if not min(c.visible(s)-planner.half-.3,option.room)>needed:
        return False
    # Enclose the whole rotating chassis, the static return and its
    # uncertainty, plus tracking drift and a further half metre of reserve.
    drift=max(abs(error),abs(lateral))
    radius=math.hypot(planner.half+.15,planner.wide+.10)+.35+drift+.5
    hits=[q for q,_,_ in c.hits.values()]
    if not all(abs(((q-position)/forward).imag)>=radius for q in hits):
        return False
    r=c.road
    previous=position
    distance=0.
    for j in range(i+1,min(i+285,driver.end)+1):
        y=curve.offset(j)+error*max(0,1-(j-i)/12)
        if (abs(y-curve.goal)>.5 or abs(r.k[j])>.004 or
                j-i>=58 and not c.in_beams(j,y,planner.wide+.15+drift)):
            return False
        q=r.p[j]+1j*y*r.f[j]
        step=q-previous
        length=abs(step)
        if not 0<length<=2:
            return False
        for hit in hits:
            delta=hit-previous
            if abs(delta)<=radius+length and abs(delta-step*clamp((delta/step).real,0,1))<=radius:
                return False
        distance+=length
        if distance>=needed:
            # The candidate already checked connected intervals on each
            # row. Its distant support must still reach the stopping point.
            return any(st>=j and 0<=s.t-row.stamp<=.52 for st,row in c.rows.items())
        previous=q
    return False


def powered_response(s,previous):
    # Handling varies by load, throttle and frame timing. In a powered
    # approach, account for measured continuing thrust over the pad lag.
    # Never shorten stopping room based on a preset name.
    if (previous is None or getattr(s,'assist',0) not in (1,2,3,4,5)
            or previous.assist!=s.assist or s.seq!=previous.seq+1
            or s.gear!=previous.gear or s.gear<1 or s.speed<4
            or min(s.gas,previous.gas)<.6 or s.brake or previous.brake
            or s.air or previous.air or s.hp!=previous.hp
            or not .01<=s.t-previous.t<NEUTRAL_AFTER):
        return 5.
    return clamp((s.planar-previous.planar)/(s.t-previous.t),5.,15.)


def straight_brake(s,road,i,slip,yaw,observed):
    """Effective deceleration over the *whole* stop on a supported straight.

    In 69 clean braking windows for the 1800 kg Hoon the lowest observed
    deceleration at 10–34 m/s was 7.53 m/s². Use 7.1 only for that
    part of the stop. Retain the original 6 below and above it.
    Degraded live response caps this prior, including across a reset.
    """
    v=s.planar
    if (v<=10 or s.mass!=1800 or s.air or s.hp<65 or abs(s.fz)>.05 or
            abs(slip)>.06 or abs(yaw)>.21 or not hasattr(road,'deck')):
        return min(6.,observed)
    n=min(road.end,i+math.ceil(stopping(v)))
    if (n<=i or max(map(abs,road.k[i:n+1]))*v*v>3. or
            any(abs(road.deck[k]-road.deck[k-1])>.05 for k in range(i+1,n+1))):
        return min(6.,observed)
    tested=min(v,34.)**2-100.
    return min(observed,v*v/(tested/7.1+(v*v-tested)/6.))


def turn_response(p,s,j,feed,slip,error,heading):
    """Small curvature and power corrections on an already selected car line.

    A positive slip here means the nose leads the velocity to the left.
    Correct a rotating tail before asking for any extra drive. Never try
    to manufacture slip or override the separate Hoon handbrake gate.
    """
    style=p.profile
    if (not style or style.cruise not in (29,37) or style.bike or
            s.air or s.speed<8 or s.gear<1 or not 0<s.dt<=.055):
        return 0.,0.
    full=style.cruise==37
    if abs(slip)>.055:
        # With slides enabled Full Send tolerates a little more rotation.
        # Unwind only while yaw exceeds the selected line in that direction.
        reserve=.075 if full and style.slide else .055
        excess=max(0.,abs(slip)-reserve)
        unwind=min(.005,.11*excess) if p.yaw*slip>0 and abs(p.yaw)>abs(feed*s.speed) else 0.
        return -math.copysign(unwind,slip),-min(1.,4.*excess)
    c,r,i,planner=p.c,p.road,p.i,p.planner
    w,option=c.world,planner.best
    if (p.hold_station is not None or planner.waiting or planner.threats or
            planner.swaps or w.tracks or min(w.gaps.values())<2 or
            c.transient or c.hits or c.crests or j<3 or j+4>p.end or
            c.ramp>=i or not hasattr(r,'junction') or r.junction[i]<30 or
            p.end-i<36 or option.reason not in ('range','goal') or
            option.width<6 or abs(option.curve.goal)>1.65 or option.exposure>.05 or
            abs(error)>.45 or abs(heading)>.15 or abs(s.fz)>.055 or
            not 0<=s.t-w.stamp<.16 or not 0<=s.seq-w.seq<=4 or
            not 0<=s.t-p.plan_time<.18 or option.room-max(0,i-p.planned)<32):
        return 0.,0.
    # Look only a few metres farther along the supported bend, tapering
    # off on an S transition or as the front wheels reach the exit.
    here=sum(r.k[j-3:j+1])*.25
    ahead=sum(r.k[j+1:j+5])*.25
    if here*ahead<0 or max(abs(here),abs(ahead))>.044:
        return 0.,0.
    tightening=max(0.,abs(ahead)-abs(here))
    correction=min(.002,tightening*(.19 if full else .12)) if ahead*feed>0 else 0.
    # A falling lateral acceleration opens room for earlier power pickup.
    # The speed and stopping envelopes are checked at the pedal below.
    opening=clamp((abs(here)-abs(ahead))/.012,0.,1.)
    lateral=s.planar*max(abs(p.yaw),s.planar*max(abs(feed),abs(ahead)))
    room=clamp((planner.lateral-lateral)/2.,0.,1.)
    pickup=(.08 if full else .045)*room*(1.+opening)
    if full and opening>0 and abs(slip)<.035 and abs(error)<.3:
        # A full pedal was already requested for >.7 m/s headroom.
        # Spend the remaining lateral budget while the exit unwinds,
        # including on a settled inside line. No extra turn-in torque.
        pickup+=.34*opening*room*clamp(1.-abs(slip)/.035,0.,1.)
    return math.copysign(correction,ahead),pickup


def lateral_gain(profile,road,i,option,e):
    """Tighten centre tracking on narrow, continuous car bends only."""
    if (not profile or profile.bike or option.width>=4.5 or
            option.curve.goal or abs(e)>.65 or not hasattr(road,'junction') or
            road.junction[i]<22 or i<12):
        return 2.
    peak=max(map(abs,road.k[i-5:i+17]))
    return 2.+1.5*clamp((peak-.015)/.015,0.,1.)


def parallel_stop_limit(road,position):
    """Brake relative to the pin, independent of the lane's extra runout."""
    delta=(road.goal-position)/road.f[-1]
    # With only a narrow chord of the arrival disk available, a whole
    # station of quantisation can put the stop beyond its far side. Use
    # continuous along-track distance and the low-speed stopping envelope.
    return math.sqrt(2*3.6*max(0.,delta.real+.35))


class Pilot:
    def __init__(self,road,length,cruise,log=None):
        self.road=road
        self.end=min(road.end,length)
        self.c=Corridor(road,self.end,log)
        self.planner=Planner(self.c,cruise)
        self.i=0
        self.last=None
        self.yaw=self.steer=0.
        self.stop=Stop()
        self.hold_station=None
        self.history=deque(maxlen=480)
        self.retreat=None
        self.rear_wait=None
        self.reobserve=None
        self.reverse_k=0.
        self.escape=None
        self.idle=self.start=self.progress=self.no_response=None
        self.drive_stamp=None
        self.verify_stop=None
        self.parallel_check=None
        self.station=self.planned=0
        self.why='init'
        self.last_ready=-1
        self.abort=None
        self.pause=False
        self.profile=None
        self.slide=None
        self.upset=None
        self.resume_seq=None
        self.flank_fix=None
        self.powered_at=None
        self.clearing=False
        self.queue_until=0.
        self.brake_bound=7.1
        self.brake_sample=None

    def signal_queue(self,s):
        """Multiple co-directed vehicles ahead, not an isolated fixed return."""
        w=self.c.world
        if self.why!='body' or s.planar>.14 or not w.tracks:
            return False
        f=complex(s.fx,s.fy)
        p=complex(s.x,s.y)
        queue=[]
        for key,a in w.tracks.items():
            if (a.pedestrian or a.police or key not in w.observed or
                    not 0<=s.t-a.stamp<.21 or abs(a.height-s.z)>1.6 or
                    (a.heading/f).real<.88 or abs(a.velocity)>.45):
                continue
            q=(a.pos-p)/f
            if 3<q.real<32 and abs(q.imag)<5.5:
                queue.append(q)
        return any(q.real<13 and abs(q.imag)<3.25 and
                   any(abs(other-q)>5 for other in queue) for q in queue)

    def check_progress(self,s,i):
        # A four-metre progress interval can straddle a green light.
        # Permit a single short finish to that interval only for measured
        # powered forward motion. Coasting from a rear shunt cannot renew it.
        if i>=self.station+4:
            self.station=i
            self.progress=s.t
            self.clearing=False
            self.queue_until=0.
        elapsed=s.t-self.progress
        # AK02 observed a 42 s wait. Allow one signal cycle only while
        # the stationary queue remains visible. Cover one sensor reset
        # or a lead pulling away, without spending any extra trip budget.
        if elapsed>=30 and self.signal_queue(s):
            self.queue_until=min(self.progress+60,s.t+2.)
        deadline=max(self.progress+35,self.queue_until)
        if getattr(s,'gas',0)>.2 and s.speed>.8 and not s.air and s.t<=deadline:
            self.powered_at=s.t
        if s.t>deadline:
            if (s.speed>.8 and self.powered_at is not None and
                    0<=s.t-self.powered_at<.35 and not self.retreat):
                self.clearing=True
            if not self.clearing or s.t>deadline+3:
                raise ValueError('no net progress')

    def invalidate(self,s):
        """Keep the directed reference and progress budget, no local solution."""
        self.upset=None
        self.brake_sample=None
        old=self.planner
        previous=self.c
        # Never restore an old command. A short neutral
        # interval on a straight is preferable to repeated brake pulses.
        # A second interruption without a solution cannot renew the coast.
        self.coast_until=s.t
        self.survey_until=s.t
        if (old.sprint_car and self.last and old.best and old.best.reason=='range'
                and 0<s.t-self.last.t<=.18 and not old.waiting and not old.threats
                and not previous.transient and not previous.crests and not previous.hits
                and not self.retreat and not self.rear_wait and self.hold_station is None
                and old.best.room>max(45.,stopping(self.last.planar)-3)):
            self.survey_until=self.last.t+.32
        if (old.sprint_car and old.best and self.last
                and old.best.reason=='range' and not old.waiting and not old.threats
                and not previous.world.tracks and not previous.transient and not previous.crests
                and not previous.hits and old.best.age+s.t-self.last.t<=.42
                and not self.retreat and not self.rear_wait and self.hold_station is None
                and 0<s.t-self.last.t<=.18 and old.best.room>=45):
            self.coast_until=self.last.t+.22
        # During a wide pass, losing the trajectory must not shrink the
        # localization window across the car. Preserve only which side
        # and how far the last observed pose was from this same road.
        # A second dropout without a solution cannot renew this fix.
        if old.best and self.last:
            pos=complex(self.last.x,self.last.y)
            offset=((pos-self.road.p[self.i])/self.road.f[self.i]).imag
            reach=min(6.1,abs(old.best.curve.offset(self.i))+1.2,abs(offset)+.8)
            if reach>5 and offset*old.best.curve.offset(self.i)>0:
                self.flank_fix=(offset,reach,s.t+.6)
        self.c=Corridor(self.road,self.end,self.c.log)
        self.c.sensor=previous.sensor
        # Keep negative evidence with its original expiry. No old clearance.
        self.c.hits=previous.hits
        self.c.confirmed=previous.confirmed
        self.c.bands=previous.bands
        self.c.shallow=previous.shallow
        self.c.floor=s.seq
        if self.parallel_check:
            # Keep only the hold and its original deadline. All evidence
            # and the continuous rest timer must be earned again.
            self.c.stop_scan=self.parallel_check[1]
        self.planner=Planner(self.c,old.cruise)
        self.planner.retries=old.retries
        self.planner.attempts=old.attempts
        self.planner.failed=old.failed
        self.planner.passed=old.passed
        self.planner.squeeze_start=old.squeeze_start
        self.planner.merge_intent=old.merge_intent
        # Carry identity and intent only. No actor state, curve, or turn
        # command survives a lost lease. A fresh sweep must buy the lane.
        if old.race_car and old.resume_pass:
            self.planner.resume_pass=old.resume_pass
            self.planner.resume_behind=old.resume_behind
            self.planner.resume_floor=old.resume_floor
        elif (old.race_car and old.waiting and old.best and
                abs(old.best.curve.goal)>1.55 and not old.best.curve.rejoin):
            self.planner.resume_pass=(frozenset(old.waiting),
                1 if old.best.curve.goal>0 else -1,s.t+.45)
            if self.last:
                # Only a last positively observed rear ID may subsequently
                # be cleared by new inward gap sweeps after losing sight.
                self.planner.resume_behind=frozenset(
                    k for k,a in old.reservations.items()
                    if k in previous.world.observed and 0<=self.last.t-a.stamp<.15
                    and ((a.pos-pos)/self.road.f[self.i]).real < -a.error)
                # A vehicle that left down a side street may already be
                # outside the sensor at interruption. Keep its last occupied
                # station as a veto until we have passed the footprint. The
                # gap and trajectory must still be observed from scratch.
                r=self.road
                for key,a in old.reservations.items():
                    if a.pedestrian or a.police:
                        continue
                    j=min(range(max(0,self.i-40),min(r.end,self.i+70)+1),
                          key=lambda j:abs(a.pos-r.p[j]))
                    self.planner.resume_floor[key]=j+8+a.error
        pulse=self.slide
        self.slide=None
        if self.profile:
            self.profile.apply(self)
        if self.slide and pulse and pulse.began is not None:
            # A hitch ends a pulse. Reacquiring this same road must not
            # re-arm the handbrake or skip the controlled return of power.
            self.slide.began=pulse.began
            self.slide.released=s.t if pulse.released is None else pulse.released
        self.last=self.hold_station=self.escape=self.retreat=self.reobserve=None
        self.no_response=self.idle=self.verify_stop=None
        self.stop=Stop()
        self.pause=False
        self.history.clear()
        self.last_ready=-1
        self.steer=self.yaw=self.reverse_k=0.
        self.resume_seq=s.seq
        self.resume_t=s.t
        self.why='resense'

    def service_response(self,s):
        # Use the calibration window, never the first derivative as the
        # pressure comes up. At ret89queue 10.40 the first frame measured
        # 4.3 m/s² and the next 0.15 s averaged over 11 m/s².
        a=self.brake_sample
        if (s.brake<.88 or s.gas>.02 or s.air or s.planar<8 or abs(s.fz)>.055
                or abs(self.steer)>.52 or abs(self.yaw)>.21 or s.dt>=NEUTRAL_AFTER):
            self.brake_sample=None
        elif a is None or s.hp!=a.hp or not 0<s.t-a.t<=.32:
            self.brake_sample=s
        elif s.t-a.t>=.18:
            measured=clamp((a.planar-s.planar)/(s.t-a.t),3.8,7.1)
            self.brake_bound=min(self.brake_bound,measured)
            self.brake_sample=s

    def resense(self,s,i,heading):
        # A frame drop is not an obstacle. Until a complete road batch
        # arrives a new, empty near sweep may permit *neutral only*.
        # No renewing the interval without a new solved trajectory.
        c=self.c
        w=c.world
        if (s.t<getattr(self,'survey_until',-1) and c.full_send_car
                and self.resume_seq is not None and c.last_scan>=self.resume_seq
                and 0<=s.t-w.stamp<=.12 and getattr(c,'near_clear',False)
                and not c.hits and not c.transient and not w.tracks
                and not s.air and s.gear>0 and s.planar>10 and abs(heading)<.045
                and abs(s.fz)<.04 and self.end-i>stopping(s.planar)+15
                and max(map(abs,self.road.k[i:i+35]))<.004
                and w.strip_ok(1) and w.strip_ok(-1)):
            return 0,0,0,0,'resense'
        if (s.t<getattr(self,'coast_until',-1) and self.c.full_send_car
                and self.planner.sprint_car and not self.c.world.tracks and not self.c.transient
                and not c.hits and not s.air and s.gear>0 and s.planar>10 and abs(heading)<.10
                and self.end-i>stopping(s.planar)+15
                and max(map(abs,self.road.k[i:i+30]))<.009):
            return 0,0,0,0,'resense'
        return 0,*self.stop.step(s),'resense'

    def rear_clearance(self,s,scan,p,f):
        # A parked veto survives loss of a trajectory. It can only issue
        # a hold, then request a new survey. Never resume the old reverse.
        origin,heading,key,until,seq=self.rear_wait
        if (s.t>=until or abs(p-origin)>.10 or abs(phase(f/heading))>.04
                or s.planar>.14):
            raise ValueError('retreat incomplete')
        w=self.c.world
        bodies=list(objects(self.c,s))
        pedals=self.stop.step(s)
        if contact(p,p,f,s.z,0,0,bodies,2.85,1.4)[0]:
            raise ValueError('retreat occupied')
        if (scan[0]<=seq or w.seq<=seq or key not in w.observed
                or not 0<=s.t-w.tracks[key].stamp<=.20 or min(scan[-3:])<10
                or contact(p,p-f,f,s.z,0,1.8,bodies,2.85,2.12)[0]):
            return 0,*pedals,'settle'
        self.rear_wait=None
        self.reobserve=s.seq,s.t
        self.c.rows.clear()
        self.c.rear.clear()
        self.c.terminal.clear()
        self.idle=self.no_response=None
        self.why='replan'
        return 0,*pedals,self.why

    def backing(self,s,scan,p,f):
        anchor,axis,started=self.retreat
        q=(anchor-p)/axis
        k=self.reverse_k
        predicted,g=reverse_pose(anchor,axis,q.real,k)
        ahead,_=reverse_pose(anchor,axis,3,k)
        unsafe=contact(p,ahead,axis,s.z,0,1.8,list(objects(self.c,s)),2.85,1.4+abs(k)*8)[0]
        if (unsafe or min(scan[-3:])<10 or abs(p-predicted)>.4 or abs(phase(f/g))>.16
            or s.speed>1 or s.speed< -2.6
            or q.real+.27*s.planar+s.planar**2/8>=2.8 or s.t-started>3):
            self.why='settle'
        if self.why=='settle':
            pedals=self.stop.step(s)
            if self.stop.settled(s):
                # On a curved reverse the body origin can finish on the
                # other side of the predicted rear-axle arc. Keep the
                # moving brake limits. At rest only, allow a fresh survey
                # inside the already checked straight part of its sweep.
                missed=abs(p-predicted)>.4
                if (not -.10<=q.real<=4 or abs(phase(f/g))>.16 or
                        (missed and not (k and 1<=q.real<=3 and abs(q.imag)<=.30
                            and abs(p-predicted)<=.60))):
                    raise ValueError('retreat incomplete')
                if missed and unsafe:
                    # A passing car can veto the predicted reverse sweep
                    # while the actual stopped footprint is clear.
                    w=self.c.world
                    actor=next((key for key,a in w.tracks.items()
                                if key in w.observed and not a.pedestrian
                                and 0<=s.t-a.stamp<=.20 and abs(a.height-s.z)<2
                                and -22<((a.pos-p)/f).real<0 and abs(a.pos-p)<22
                                and (a.velocity/f).real>2),None)
                    if actor is None:
                        raise ValueError('retreat incomplete')
                    self.rear_wait=p,f,actor,started+4.5,s.seq
                    self.retreat=self.escape=self.planner.best=None
                    return self.rear_clearance(s,scan,p,f)
                if missed and min(scan[-3:])<10:
                    # A passing rear vehicle can still occupy a ray after
                    # braking. Stay latched in settle for a fresh sweep.
                    # Never resume reverse or apply the predicted successor.
                    if min(scan[-3:])>=6 and s.t-started<4.5:
                        return 0,*pedals,'settle'
                    raise ValueError('retreat incomplete')
                self.retreat=None
                self.stop=Stop()
                self.idle=None
                if q.real<1 or missed:
                    # A new object or a growing uncertainty envelope can
                    # interrupt a retreat almost at once. The successor was
                    # checked from 2.5 m back. Never apply it from here.
                    # Preserve blockers, retry count and progress deadline.
                    self.reobserve=s.seq,s.t
                    self.planner.best=None
                    self.c.rows.clear()
                    self.c.rear.clear()
                    self.c.terminal.clear()
                else:
                    self.planner.best=self.escape
                self.escape=None
                self.no_response=None
                self.why='replan'
            return 0,*pedals,self.why
        steer=-math.copysign(.36+.64*(abs(k)/.2)**.55,k) if k else 0
        return steer,0,clamp(.23+.24*(1.65+s.speed),0,.48),0,'reverse'

    def can_back(self,s,p,f,scan):
        if (self.planner.retries>=2 or abs(s.fz)>.08 or min(scan[-3:])<10
                or self.planner.waiting or self.planner.flank_side
                or self.why not in ('body','bend','edge','stuck')):
            return False
        # Require clearance along the actual retreat. A car in another
        # lane need not block a retreat away from it.
        depth=0
        for q,z in reversed(self.history):
            d=(p-q)/f
            if abs(d.imag)>.65 or abs(z-s.z)>.65 or d.real-depth>.85:
                break
            depth=max(depth,d.real)
            if depth>=4:
                break
        bodies=list(objects(self.c,s))
        offset=self.c.restart_offset(s,self.i)
        arcs=(0.,-.09,.09)
        if offset:
            # A straight reverse leads back into the same pinch. Prefer
            # an already supported arc that points the nose toward centre.
            # Require both fresh surveys even with a straight approach.
            if (self.planner.threats or self.planner.resume_pass or self.c.kerb_release
                    or not 0<=s.t-self.c.world.stamp<.16):
                return False
            for d,cells in ((-2,9),(-1,18),(0,36),(1,36),(2,36),(3,36),(5,36)):
                row=self.c.rows.get(self.i+d)
                if not row or not 0<=s.t-row.stamp<=.52 or len(row.ground)<cells:
                    return False
            inward=math.copysign(.09,offset)
            arcs=(inward,0.,-inward)
        for k in arcs:
            if (k or depth<4 or offset) and not self.c.reverse_support(s,k):
                continue
            end,_=reverse_pose(p,f,3,k)
            if contact(p,end,f,s.z,0,2,bodies,2.85,1.4+abs(k)*8)[0]:
                continue
            self.escape=self.planner.successor(s,self.i,p,f,2.5,k,restart=bool(offset))
            if self.escape:
                self.reverse_k=k
                self.planner.attempts.append((self.i,self.escape.curve.goal))
                return True
        return False

    def __call__(self,s,first,scan):
        # A fresh vehicle frame and lease still exist after a planning
        # failure. Do not abandon a moving car because the line folded.
        # OFF, changed owner, stale vehicle, manual input and lost focus
        # revoke at the independent pad, outside this controller.
        if self.abort is None:
            try:
                return self.control(s,first,scan)
            except ValueError as exc:
                self.abort=str(exc)
                self.stop=Stop()
        pedals=self.stop.step(s)
        if self.stop.settled(s):
            raise ValueError(self.abort)
        return 0,*pedals,'fail-stop'

    def at_rest(self,s,first,p,e,heading,left,near,pedals,*,resurvey=False):
        r=self.road
        if hasattr(r,'deck') and self.end==r.end and left<=4:
            from terminal import evidence, parallel_sections, stationary_support
            proof=evidence(self.c,s,first,self.planner.waiting)
            # A direct pin can lose the entire rolling survey on a slope.
            # Spend the existing parked scan budget on the footprint before
            # releasing the brake. Do not infer ground from the GPS deck.
            direct=self.c.full_send_car and not getattr(r,'stop_bound',None)
            if (self.c.full_send_car and not stationary_support(proof)
                    and proof['clear'] and abs(p-r.goal)<=4
                    and abs(e)<=2 and abs(heading)<=.45 and abs(s.z-first.gz)<=2
                    and not s.air and s.planar<.05 and self.parallel_check is None):
                span=parallel_sections(self.c,s,proof)
                if span:
                    # Discard rolling evidence and fence off any older
                    # request still being sampled by the observer.
                    self.parallel_check=(s,span)
                    self.c.stop_scan=span
                    self.c.terminal.clear()
                    self.c.floor=s.seq+1
                    self.c.batch=span[0]
                    print('checking parallel stop',proof,flush=True)
                    return 0,0,0,1,'checking-stop'
            if self.parallel_check and not stationary_support(proof):
                return 0,0,0,1,'checking-stop'
            # A direct stop already checks the actual rotated hull and
            # heading below. Only a kerb or resurvey demands parallelism.
            strict=resurvey or getattr(r,'kerb_bound',None)
            if (abs(p-r.goal)<=4 and
                    ((direct and not stationary_support(proof)) or
                     (strict and not (proof['support'] and proof['clear'] and proof['aligned'])))):
                # Complete the stationary scan before judging a
                # kerbside stop. A missing row cannot verify it.
                if self.verify_stop is None:
                    self.verify_stop=s.t
                if s.t-self.verify_stop<1.2:
                    return 0,*pedals,'checking-stop'
                raise ValueError('unverified terminal stop' if resurvey or direct else 'unverified kerbside stop')
            print('terminal',proof,flush=True)
            if getattr(r,'stop_bound',None) and (not proof.get('same_deck') or abs(p-r.goal)>4):
                return 0,*pedals,'reapproach'
        if (self.end==r.end and left<=4 and abs(p-r.goal)<=4 and abs(s.z-first.gz)<=2
                and abs(heading)<=.45 and abs(e)<=2 and s.planar<.14):
            return 0,0,0,0,'arrived'
        if near:
            if self.end<r.end:
                return 0,0,0,0,'done'
            raise ValueError('outside arrival gate')

    def uphill_finish(self,s,first):
        """Continue a moving, verified straight finish. Never restart at rest."""
        r,c,planner=self.road,self.c,self.planner
        if (not c.full_send_car or self.end!=r.end or not hasattr(r,'deck')
                or r.end<7 or getattr(r,'stop_bound',None) or getattr(r,'kerb_bound',None)
                or self.hold_station is not None or self.stop.held is not None
                or self.verify_stop is not None or self.no_response is not None
                or planner.waiting or planner.threats or len(planner.swaps)>3
                or c.crests or c.ramp>=self.i or s.air or abs(self.yaw)>.08
                or not .16<s.planar<=2.1 or s.speed<.95*s.planar
                or abs(s.z-first.gz)>1.2):
            return
        from terminal import uphill_room
        room=uphill_room(c,s)
        if not room:
            return
        limit=speed_limit(room,0,planner.brake,planner.power,planner.lag)
        target=min(1.55,limit)
        if target<.65 or s.planar>min(limit,target+.3):
            return
        # Keep steering centred. On the climb, reducing power decelerates
        # without engaging reverse or latching the handbrake prematurely.
        self.idle=None
        self.steer=0.
        return 0,clamp(pedal_request(target,s.planar,s.fz,False,'goal'),0,.42),0,0,'uphill-finish'

    def control(self,s,first,scan):
        begin=time.perf_counter()
        # A traction failure requires consecutive powered commands.
        # Traffic holds, survey frames and reverse commands interrupt it.
        # Once stuck, allow the controlled stop to finish before backing.
        if self.why!='stuck' and (self.drive_stamp is None or
                                  not 0<s.t-self.drive_stamp<NEUTRAL_AFTER):
            self.no_response=None
        self.drive_stamp=None
        r=self.road
        v=s.planar
        p=complex(s.x,s.y)
        f=complex(s.fx,s.fy)
        if abs(f)<.85:
            raise ValueError('orientation')
        f/=abs(f)
        if self.start is None:
            self.progress=self.start=s.t
        if self.last:
            dt=s.t-self.last.t
            if not 0<dt<LEASE_LIMIT:
                raise ValueError('clock discontinuity')
            if dt>=NEUTRAL_AFTER:
                self.invalidate(s)
        calibrated=self.profile and self.profile.hoon and self.planner.sprint_car
        if self.last:
            prev=complex(self.last.fx,self.last.fy)
            self.yaw+=min(1,dt/.09)*(phase(f/prev)/dt-self.yaw)
            if calibrated:
                self.service_response(s)
            elif self.last.brake>.6 and v>6 and abs(self.yaw)<.18:
                measured=clamp((self.last.planar-v)/dt,3.8,7.5)
                self.planner.brake+=min(.08,dt*.9)*(measured-self.planner.brake)
        previous=self.last
        self.last=s
        # The lattice includes a 4.8 m hold. Allow its tracking reserve
        # only while it is actually selected, retaining the heading veto.
        held=self.planner.best
        radius=max(5,abs(held.curve.offset(self.i))+1.2) if held else 5
        if self.flank_fix:
            side,reach,expires=self.flank_fix
            if held or s.t>expires:
                self.flank_fix=None
            elif ((p-r.p[self.i])/r.f[self.i]).imag*side>0:
                radius=reach
        self.i,e=r.project(p,f,self.i,radius=min(6.1,radius))
        i=self.i
        left=self.end-i
        heading=phase(f/r.f[i])
        slip=phase(f/complex(s.vx,s.vy)) if v>2 else 0.
        if calibrated:
            self.planner.brake=straight_brake(s,r,i,slip,self.yaw,self.brake_bound)
        dynamics=self.planner.response
        if self.planner.sprint_car:
            dynamics.observe(s,self.yaw,slip,self.steer)
            if dynamics.brake_cap is not None:
                self.planner.brake=min(self.planner.brake,dynamics.brake_cap)
        if v>4 and abs(slip)>.42:
            raise ValueError('slip')
        self.check_progress(s,i)
        if self.parallel_check:
            anchor,_=self.parallel_check
            if (s.air or v>=.05 or left>4 or abs(e)>2 or abs(heading)>.45
                    or abs(p-r.goal)>4 or abs(s.z-first.gz)>2
                    or math.dist((s.x,s.y,s.z),(anchor.x,anchor.y,anchor.z))>.04):
                raise ValueError('stationary parallel check lost pose')
            if s.t-anchor.t>=1.2 and (self.resume_seq is not None or not self.stop.settled(s)):
                raise ValueError('interrupted parallel check')
        # During a retreat and its settling phase reserve every batch
        # for the rear sweep. A forward-only fine survey here changes
        # which reverse arcs have fresh clearance on the next decision.
        if self.retreat:
            self.c.deep=False
        if self.resume_seq is not None and not scan:
            raise ValueError('expired scene')
        if self.resume_seq is not None and scan[0]<self.resume_seq:
            if s.t-self.resume_t>1.2:
                raise ValueError('missing recovery scan')
            if self.c.full_send_car and s.planar>4 and self.end-i>=86:
                # Survey concurrently. Still no road acceptance, steering
                # or drive output until both observation streams recover.
                self.c.request_survey(s,i)
            return self.resense(s,i,heading)
        reacquiring=self.resume_seq is not None
        fresh=self.c.update(s,i,scan)
        w=self.c.world
        if self.planner.sprint_car:
            # The trip coordinator inspected the previous sweep. Plan on
            # the actor set just observed, including newly arriving units.
            from pursuit import interceptors
            # Absence on one scan cannot clear a veto set by the trip.
            current=interceptors(w,s)
            if current:
                self.planner.threats=current
        if self.resume_seq is not None:
            if s.t-self.resume_t>1.2:
                raise ValueError('reacquisition failed')
            if (self.c.last_scan<self.resume_seq or self.c.ready<self.resume_seq or
                    not self.c.rows or s.t-w.stamp>.20 or s.dt>=NEUTRAL_AFTER):
                return self.resense(s,i,heading)
            self.resume_seq=None
        if self.parallel_check and s.t-anchor.t>=1.2:
            if (self.c.last_scan<=anchor.seq or not 0<=s.t-w.stamp<=.20
                    or s.seq-w.seq>6 or (self.pause and not fresh)):
                raise ValueError('stale parallel check')
            if not getattr(r,'stop_bound',None):
                raise ValueError('unverified terminal stop')
            print('unverified parallel stop',flush=True)
            return 0,0,0,1,'reapproach'
        if self.c.last_scan>=0:
            age=s.t-w.stamp
            if age>.46 or s.seq-w.seq>10:
                raise ValueError('expired scene')
            if age>.20 or s.seq-w.seq>6 or s.dt>.115 or (self.pause and not fresh):
                # roll06 lost a complete brake command when a 164 ms
                # render frame fell between scans. Never replay the old
                # steering/throttle. Require a new matched observation.
                self.pause=True
                return 0,*self.stop.step(s),'scene-brake'
            self.pause=False
        if self.parallel_check:
            pedals=self.stop.step(s)
            if not self.stop.settled(s) or self.c.last_scan<=self.parallel_check[0].seq:
                return 0,*pedals,'checking-stop'
            return self.at_rest(s,first,p,e,heading,left,True,pedals)
        if self.rear_wait:
            return self.rear_clearance(s,scan,p,f)
        if self.retreat:
            return self.backing(s,scan,p,f)
        if self.reobserve is not None:
            seq,stamp=self.reobserve
            if s.t-stamp>1.2 or s.planar>.18:
                raise ValueError('interrupted retreat lost parking')
            if (self.c.last_scan<=seq or self.c.ready<=seq or
                    not any(row.stamp>stamp for row in self.c.rows.values())):
                return 0,*self.stop.step(s),'resense'
            self.c.rows={j:r for j,r in self.c.rows.items() if r.stamp>stamp}
            self.last_ready=-1
            self.reobserve=None
        if not self.history or abs(p-self.history[-1][0])>.16:
            self.history.append((p,s.z))
        planner=self.planner
        if self.c.last_scan>=0 and (fresh or self.last_ready!=self.c.ready):
            self.last_ready=self.c.ready
            planner.street_turn=(street_budget(self.profile,s,slip,heading,e,w)
                                 if calibrated and not reacquiring and self.hold_station is None else None)
            planner.plan(s,i,e,heading,self.yaw)
            self.planned=i
            self.plan_time=s.t
        option=planner.best
        if not option:
            # A reset can land exactly at the final station before rest
            # latches. No forward section exists there. Recheck the current
            # road and actors and use the same rest gate as a planned stop.
            if i==self.end==r.end and hasattr(r,'deck') and self.c.last_scan>=0:
                pedals=self.stop.step(s)
                row=self.c.rows.get(i)
                if (row and 0<=s.t-row.stamp<.55 and 0<=s.t-w.stamp<=.20
                        and self.stop.settled(s)
                        and any(lo<=e-planner.wide and e+planner.wide<=hi
                                for lo,hi,_ in row.intervals(s.z-.42,.45,e,r.deck[i]))):
                    return self.at_rest(s,first,p,e,heading,left,True,pedals,resurvey=True)
            if s.t-self.start>1.2 and self.c.ready<0:
                raise ValueError('no sections')
            if self.idle is None:
                self.idle=s.t
            if s.t-self.idle>2:
                raise ValueError('no support')
            return 0,*self.stop.step(s),'sense'
        curve=option.curve
        lag=planner.lag
        j=min(self.end,i+round(v*lag))
        error=e-curve.offset(i)
        future=phase(f/r.f[j])+lag*self.yaw-curve.angle(j)
        lateral=error+v*lag*(.5*(heading-curve.angle(i)+future)-.55*slip)
        genes=self.profile.genes if self.profile else None
        look=max(8,4+v*(genes.steer_preview if genes else .56))
        feed=sum(r.k[max(0,j-3):j+5])/8+(curve.offset(j+3)-2*curve.offset(j)+curve.offset(j-3))/9
        bend=0.
        # At low speed the velocity vector turns into the corner
        # before the chassis aligns. Follow the measured direction
        # of travel with a shorter preview on these tight bends.
        if self.profile and not self.profile.bike and v<14:
            peak=max(map(abs,r.k[max(0,i-4):i+16]))
            bend=clamp((peak-.04)/.02,0.,1.)
            u=min(bend,(14-v)/4,abs(feed)/.04)
            future-=.7*u*clamp(slip,-.14,.14)
            look-=u*max(0.,look-max(5.,3.+v*.42))
        response=genes.steer_response if genes else 2.
        k=feed-response*future/look-lateral_gain(self.profile,r,i,option,e)*lateral/look**2
        turn,pickup=turn_response(self,s,j,feed,slip,error,heading)
        k+=turn
        gain=clamp(.216-.003*v,.09,.2)
        if self.profile and v<14 and abs(feed)>.025:
            # At low speed the calibrated stick-to-curvature slope is
            # higher. The former high-speed approximation oversteered at
            # tight apexes. Blend rather than switch at either threshold.
            u=min(1.,(14-v)/4,(abs(feed)-.025)/.035)
            gain+=u*((.265 if self.profile.bike else .248)-gain)
        # Blend the same measured low-speed gain through corner
        # entry and exit, where feed-forward curvature is still small.
        if bend:
            gain+=min(bend,(14-v)/4)*(.248-gain)
        if planner.sprint_car and v>=14 and abs(slip)<.055 and abs(heading)<.14:
            gain=planner.response.steering(v,gain)
        desired=-math.copysign(min(.86,.36+.64*(abs(k)/gain)**.55),k) if abs(k)>.0006 else 0
        if self.profile and self.profile.bike and v<8:
            walking=-math.copysign(min(.77,.4+1.35*abs(k)),k) if abs(k)>.001 else 0
            desired+=min(1.,(8-v)/4)*(walking-desired)
        sprint=planner.sprint_car
        # During a measured slide, unwind the steering in the direction of
        # travel while yaw is building. Keep the loss-of-control cutout.
        commanded=(self.slide and self.slide.began is not None and
                   (self.slide.released is None or s.t-self.slide.released<.8))
        if (calibrated and s.assist==6 and not s.air and not commanded
                and not reacquiring and self.hold_station is None
                and not planner.threats and not planner.waiting
                and not self.c.transient and not planner.resume_pass
                and not planner.reservations and not planner.flank_side
                and option.reason=='range' and option.room>30
                and abs(error)<.55 and abs(slip)<.055 and abs(heading)<.14):
            desired=street_trim(v,k,desired)
        if (commanded and not s.air and abs(error)<1.1 and abs(slip)>.10):
            self.upset=None
            desired=flat_steer(desired,slip,self.yaw)
        elif calibrated and not commanded:
            desired=catch_upset(self,s,previous,slip,error,desired)
        else:
            self.upset=None
        slew=6*s.dt
        if (sprint and reacquiring and option.reason=='range' and option.room>30
                and 4<v<14 and abs(curve.goal)<=1 and abs(feed)>.045
                and not planner.threats and not self.c.transient and not s.air):
            # The pad went neutral, but the car is still in the bend. Apply
            # the newly solved steering demand on the first *fresh* frame.
            slew=max(slew,.75)
        self.steer+=clamp(desired-self.steer,-slew,slew)
        gap=option.room-max(0,i-self.planned)
        if getattr(self.c,'sprint',False):
            gap=min(gap,max(0.,self.c.visible(s)-planner.half-.3))
        if self.hold_station is not None:
            # Strategic stop before a fork. Keep the selected steering
            # trajectory and every local limit, only reduce available room.
            gap=min(gap,max(0,self.hold_station-i))
        pace=r.limit[j]
        if (option.limit>planner.cruise and pace==planner.cruise and
                getattr(r,'fast_limit',None) and r.fast_limit[0]==planner.open_speed):
            pace=r.fast_limit[1][j]
        if (planner.street_turn and option.reason=='range' and gap>=35
                and not planner.waiting and not planner.threats and not self.c.transient
                and not self.c.crests and not w.tracks and not curve.rejoin
                and abs(curve.goal)<=1.65 and option.width>=7 and self.hold_station is None
                and street_budget(self.profile,s,slip,heading,error,w)):
            # Never lift independent stops or terminal limits. Recompute only
            # the original geometry envelope, including its braking preview.
            if not hasattr(self,'turn_limits'):
                self.turn_limits=r.speed_envelope(planner.cruise,planner.street_turn)
            if pace==r.limit[j] and pace<planner.cruise:
                pace=self.turn_limits[j]
        tracks=w.tracks.values()
        if (planner.race_car and planner.waiting and abs(curve.goal)>1.55 and not curve.rejoin
                and option.reason in ('range','split','edge','body','bend') and gap>=24
                and not planner.threats and not self.c.transient and abs(error)<.65
                and 0<=s.t-self.plan_time<.12):
            # Don't apply a straight-line following limit to the car that
            # we just swept around. Its envelope stays in every body sweep.
            tracks=(a for key,a in w.tracks.items() if not swept_lead(
                    s,planner,curve,key,a,i,gap,p,f))
        # A measured boost can increase stopping room, never justify
        # assuming more passing power than the underlying vehicle has.
        thrust=max(planner.power,powered_response(s,previous)) if sprint else planner.power
        room_cap=speed_limit(gap,0,planner.brake,thrust,lag)
        traffic_cap=closing_limit(s,tracks,planner.brake,thrust,lag)
        speed=min(option.limit,pace,room_cap,traffic_cap)
        if sprint:
            speed=min(speed,planner.paired_yield(s,i,e))
        # A paired approach extends the reference past the pin for both
        # vehicle types. Brake for the pin, never the end of that runout.
        parallel=(self.end==r.end and left<=14 and getattr(r,'stop_bound',None)
                and abs(heading)<.2)
        if parallel:
            speed=min(speed,parallel_stop_limit(r,p))
        for crest,cap in self.c.crests.items():
            speed=min(speed,math.sqrt(cap*cap+2*planner.brake*max(0,crest-j-5)))
        self.why=option.reason
        self.c.parking=v<.14 and (option.room<5 or self.no_response is not None)
        if hasattr(r,'deck') and left<=4 and self.end==r.end:
            self.c.parking=False
        if option.reason=='edge' and option.room<14:
            self.c.refine=True
        elif v>5:
            self.c.refine=False
        if abs(error)>1.4 or len(planner.swaps)>3:
            speed=0
            self.why='tracking'
        # Slow queues previously triggered a full stop at station -5.
        # Use the remaining arc and measured speed to coast into the
        # existing gate. Obstacle and support brakes still take priority.
        near=left<=2 or (left<6 and v<3.6 and left<=1.9+.12*v+v*v/7.2)
        if parallel and left<7 and v<6:
            near |= ((r.goal-p)/r.f[-1]).real <= .09*v+min(v,3.6)**2/9
        if near or speed<.65 or (gap<2.1 and v<3.6):
            # The stop branch may have suppressed the tracker's requested
            # steering. Use measured wheel centring in that case.
            if (near and option.reason=='goal' and self.why=='goal' and left<=3
                    and abs(error)<.25 and abs(heading)<.12
                    and (abs(self.steer)<.55 or s.centered==1 and self.idle is not None)):
                rolling=self.uphill_finish(s,first)
                if rolling:
                    return rolling
            pedals=self.stop.step(s)
            # Entering the stop branch must not relax emergency braking
            # at a body obstruction. Preserve parking and reverse guards.
            if not near and option.reason=='body' and gap<2.1 and s.speed>8 and pedals[1]:
                pedals=0,1,0
            if self.idle is None:
                self.idle=s.t
            if self.stop.settled(s):
                result=self.at_rest(s,first,p,e,heading,left,near,pedals)
                if result:
                    return result
                delay=genes.recovery_delay if genes else 1.1
                if sprint and not near and option.reason in ('edge','body','bend','stuck'):
                    delay-=.38
                if (self.hold_station is None and fresh and s.t-self.idle>delay
                        and self.can_back(s,p,f,scan)):
                    self.retreat=p,f,s.t
                    planner.failed.append(i)
                    planner.retries+=1
                    self.stop=Stop()
                    self.why='back'
        else:
            self.idle=None
            demand=pedal_request(speed,v,s.fz,planner.full_send,self.why)
            if pickup<0 and demand>0:
                demand=max(0.,demand+pickup)
            elif (pickup>0 and 0<demand<1 and v+.25<speed and
                    gap>stopping(v,0,lag,planner.brake,planner.power)+5):
                demand=min(1.,demand+pickup*min(1.,speed-v-.25))
            if self.profile:
                demand=self.profile.throttle(demand,slip,self.yaw,feed,v,left)
            if self.upset is not None and self.upset[0]==s.seq:
                demand=min(demand,0.)
            # bend is active only on car profiles. Keep enough room to
            # remeasure the outside kerb after a mid-turn traffic stop.
            demand=corner_launch(demand,bend,heading,gap,v)
            if sprint:
                demand=planner.response.exit_power(demand,slip,self.yaw)
            if option.reason=='squeeze':
                demand=min(demand,.27)
            if demand<=.5 or v>.25:
                self.no_response=None
            elif self.no_response is None:
                self.no_response=s.t
            if self.no_response is not None and s.t-self.no_response>.8:
                self.why='stuck'
                pedals=self.stop.step(s)
                if self.stop.settled(s):
                    if not self.can_back(s,p,f,scan):
                        raise ValueError('immobilized')
                    self.retreat=p,f,s.t
                    planner.failed.append(i)
                    planner.retries+=1
                    self.stop=Stop()
            else:
                self.stop=Stop()
                pedals=max(0,demand),max(0,-demand) if s.speed>3.6 else 0,0
        pulse=False
        if self.slide is not None:
            pedals,pulse=self.slide.command(self,s,slip,heading,error,feed,gap,pedals)
        if pedals[0]>.5 and not pedals[1] and not pedals[2] and v<=.25:
            self.drive_stamp=s.t
        elif self.why!='stuck':
            self.no_response=None
        latency=(time.perf_counter()-begin)*1000
        # One observation only. The optional handling companion independently
        # checks actual pedal delivery, shift, slip and measured native pull.
        if (sprint and getattr(s,'assist',0) in (4,5) and not self.upset and not commanded and self.hold_station is None
                and pedals==(1.,0,0) and abs(self.steer)<.46 and abs(slip)<.045
                and abs(k)*v*v<3 and abs(heading)<.045 and abs(error)<.5
                and abs(self.yaw)<.16 and not planner.waiting and not planner.threats
                and not self.c.transient
                and not self.c.crests and 0<=s.t-w.stamp<.115
                and (self.c.long_range or (s.assist==5 and v<23 and option.width>=6))
                and clear_power_lane(self,s,i,p,f,error,lateral,speed,gap)):
            self.power_seq=s.seq
        label=(f'{self.why},{i},{error:.3f},{speed:.2f},{self.yaw:.3f},{slip:.3f},{k:.4f},'
               f'{curve.goal:.2f},{gap:.2f},{option.width:.1f},{option.age:.3f},{s.t-w.stamp:.3f},'
               f'{latency:.3f},{planner.brake:.2f},{len(planner.waiting)},'
               f'{option.limit:.2f},{pace:.2f},{room_cap:.2f},{traffic_cap:.2f},{planner.street_turn or 0}')
        return self.steer if pulse or not pedals[2] else 0,*pedals,label
