"""One closed-loop trial. No socket, process, game or wall clock dependency."""
from contextlib import redirect_stdout
from dataclasses import replace
from random import Random
from io import StringIO
import math
from engine import prepare,Trip,owned,Profile
from physics import Vehicle
from pass_monitor import PassMonitor
from sensors import Sensor,overlap,contact_motion,glance
from transport import NEUTRAL_AFTER, LEASE_LIMIT
from terminal_brake import permitted,braking,parked


class Scheduled:
    def __init__(self,clock,fn,args):
        self.clock,self.ready=clock,clock.t+.125
        self.error=None
        try:
            self.value=fn(*args)
            if (isinstance(self.value,tuple) and self.value and
                    hasattr(self.value[0],'cells')):
                # Mid-drive stationary tiles are staggered at 48 cells
                # per observer frame. Traffic keeps moving meanwhile.
                self.ready+=math.ceil(len(self.value[0].cells)/48)/30
        except ValueError as exc:
            self.error=exc

    def done(self):
        return self.clock.t>=self.ready

    def result(self):
        if not self.done():
            raise RuntimeError('early route')
        if self.error:
            raise self.error
        return self.value


class Clock:
    t=0.
    def submit(self,fn,*args):
        return Scheduled(self,fn,args)


def place(car,s,scene):
    p=complex(s.x,s.y)
    f=complex(s.fx,s.fy)
    h=scene.ground(p,s.z-.42)
    if h<-900 or abs(h+.42-s.z)>.75:
        return False
    a=scene.ground(p+1.2*f,h)
    b=scene.ground(p-1.2*f,h)
    slope=(a-b)/2.4 if abs(a-h)<.5 and abs(b-h)<.5 else s.fz
    car.state=replace(s,z=h+.42,vz=s.speed*slope,fz=slope)
    return True


def support_loss(scene,s,half,wide):
    """Describe a failed centre sample without supplying alternative support.

    A pair of nearby surfaces can indicate a polygon crack or a real
    divider. Neither can be identified as safe from lane polygons alone.
    This is a terminal observation, never a sensor or a scoring exception.
    """
    p=complex(s.x,s.y)
    f=complex(s.fx,s.fy)
    z=s.z-.42
    h=scene.ground(p,z)
    kind='steep' if h==-998 else 'missing' if h<-900 else 'height'
    def distance(axis,span):
        for n in range(1,1+int(span*100)):
            d=n*.01
            if abs(scene.ground(p+d*axis,z)-z)<=.75:
                return n
    return dict(kind=kind,delta_z=round(h-z,3) if h>=-900 else None,
                left_cm=distance(1j*f,wide),right_cm=distance(-1j*f,wide),
                front_cm=distance(f,half),rear_cm=distance(-f,half))


def record_contact(rec,s,kind,severity,motion):
    rec['collision']=True
    rec['contact_motion']=motion
    rec['contacts'].append(dict(kind=kind,severity=severity,time=round(s.t,3),
            normal_mps=motion.get('normal_mps'),relative_mps=motion.get('relative_mps')))


def clear_response(sensor,old,new,b,other,half,wide):
    """A separation impulse cannot supply road support or cross another obstacle."""
    p=complex(new.x,new.y)
    f=complex(new.fx,new.fy)
    scene=sensor.scene
    for x in (-half,0,half):
        for y in (-wide,0,wide):
            if not abs(scene.ground(p+f*complex(x,y),new.z-.42)+.42-new.z)<.35:
                return False
    if sensor.posts and sensor.posts.contact(old,new,half,wide):
        return False
    for obstacle in sensor.bodies:
        if obstacle is b or not obstacle.visible or abs(obstacle.z-new.z)>2:
            continue
        # Enclose the entire short correction in a padded footprint.
        pad=abs(complex(old.x,old.y)-p)
        if overlap(p,f,half+pad,wide+pad,obstacle):
            return False
    if b.kind==3:
        # Bound the prop's entire runout under 3 m/s² sliding resistance.
        reach=abs(b.p-other.p)+abs(other.velocity)**2/6
        radius=abs(complex(other.half,other.wide))+reach
        if any(o is not b and o.visible and abs(o.z-b.z)<=2 and
               abs(o.p-b.p)<=radius+abs(complex(o.half,o.wide)) for o in sensor.bodies):
            return False
        if sensor.posts:
            proxy=replace(new,x=b.p.real,y=b.p.imag,z=b.z)
            if sensor.posts.contact(proxy,proxy,radius,radius):
                return False
        for axis in (1,-1,1j,-1j):
            if not abs(scene.ground(b.p+axis*radius,b.z-.42)+.42-b.z)<.35:
                return False
    return True


def impacts(car,prev,sensor,hits,rec,half,wide):
    """Record all current hits. At most one first, unambiguous brush may continue."""
    s=car.state
    p=complex(s.x,s.y)
    reason=None
    for b,old,point in hits:
        kind=('vehicle','police','pedestrian','static')[b.kind]
        if b.light_prop:
            kind='prop'
        motion=contact_motion(s,b,half,wide,point)
        normal=motion['normal_mps']
        repeated=bool(rec['contacts']) or len(hits)>1
        severe=(repeated or kind in ('static','pedestrian','police')
                or motion['relative_mps']>8 or (normal is not None and normal>1.5))
        if (not severe and normal is not None and point==p and
                rec['mode'] in ('johnny','full') and not car.bike):
            proposed=glance(prev,s,old,b,half,wide)
            if proposed:
                new,other=proposed
                if (clear_response(sensor,s,new,b,other,half,wide) and
                        place(car,new,sensor.scene)):
                    b.p,b.velocity=other.p,other.velocity
                    v=complex(new.vx,new.vy)/complex(new.fx,new.fy)
                    car.slip=math.atan2(v.imag,v.real)
                    record_contact(rec,s,kind,'minor',motion)
                    return None
        record_contact(rec,s,kind,'severe' if severe else 'unknown',motion)
        if reason is None:
            reason=('traffic','police','pedestrian','static')[b.kind]+' contact'
    return reason


def run(case,mode='precision',limit=140,trace=None,*,restart=None,genes=None,advisor=None,sectors=None,hoon=False,intervals=None,handling=None):
    first=case.start
    s=first
    profile=Profile.parse({'precision':'22','johnny':'29','full':'37'}[mode],
                          str(int(case.bike)),'hoon' if hoon and mode in ('full','johnny') and not case.bike else '1','1')
    if genes is not None:
        profile=profile.with_genes(genes)
    bodies=[replace(b) for b in case.bodies]
    sensor=Sensor(case.scene,bodies,case.fault)
    sensor.passing_survey=profile.cruise>22 and not profile.bike
    clock=Clock()
    if handling is not None and case.bike:
        raise ValueError('car response on motorcycle')
    car=Vehicle(first,case.bike,case.seed,drift=True,handling=handling)
    rng=Random(case.seed+815)
    car.traction*=rng.uniform(.94,1.04)
    car.delay+=rng.uniform(-.009,.009)
    name=case.label
    rec=dict(seed=case.seed,case=name,mode=mode,reachable=case.reachable,
             witness=list(case.witness),arrived=False,nearest=False,route=0,
             reverse=0,passes=0,changes=0,collision=False,contacts=[],peak=0.,path=0.,
             intervention=False,reason='timeout')
    held=None
    loss=None
    observed=PassMonitor(case.bike) if sectors is not None else None
    passed=set()
    leads=set()
    log=StringIO()
    policy=None
    style=dict(slip_s=0.,steer_tv=0.,brake_s=0.,throttle_s=0.,stuck_s=0.,fast_s=0.)
    def finish(reason):
        rec['physical_stop']=policy is not None and policy.physical_stop is not None
        rec['completed']=policy is not None and policy.completed
        rec['contact_count']=len(rec['contacts'])
        if genes is not None:
            rec['style']={k:round(v,5) for k,v in style.items()}
        miss=math.hypot(s.x-first.gx,s.y-first.gy)
        rec.update(reason=reason,time=round(s.t,3),miss=round(miss,3),
                   dz=round(s.z-first.gz,3),path=round(rec['path'],3),
                   peak=round(rec['peak']*3.6,2),passes=len(passed))
        if sectors is not None:
            rec["sectors"]=sectors.finish(rec,s)
            rec["sectors"].update(moving_passes=len(observed.moving),
                    stopped_bypasses=len(observed.stopped),slow_passes=len(observed.slow))
        if not rec['arrived'] and policy and policy.driver:
            pilot=policy.driver
            best=pilot.planner.best
            i=pilot.i
            r=pilot.road
            delta=(complex(s.x,s.y)-r.p[i])/r.f[i]
            direction=complex(s.fx,s.fy)/r.f[i]
            rec['diagnosis']=dict(station=i,remaining=pilot.end-i,
                lateral=round(delta.imag,3),
                heading=round(math.atan2(direction.imag,direction.real),3),
                decision=pilot.why,waiting=len(pilot.planner.waiting),
                gap=round(best.room,2) if best and math.isfinite(best.room) else None,
                offset=round(best.curve.goal,2) if best else None,
                retries=pilot.planner.retries,
                curvature=round(max(map(abs,r.k[max(0,i-5):i+16])),4))
        return rec
    if restart is None:
        try:
            road,plan,entry=prepare(case.scene.net,first,profile,lambda ports:sensor.survey(first,ports),
                                    lambda:True,lambda:first)
        except ValueError as exc:
            return finish(str(exc))
    else:
        # A stopped pose on an existing route is a local diagnosis only.
        road,station,used_survey=restart
        if first.planar>=.14 or not 0<=station<road.end:
            raise ValueError('restart requires a stopped pose on the route')
        rec.update(case='restart',reachable='diagnostic',start_station=station)
        entry=None
    rec['route']=road.end if road else 0
    policy=Trip(road,profile,None,case.scene.net,clock,None,entry,sensor)
    if restart is not None:
        policy.driver.i=policy.driver.station=station
        policy.rejoin_tried=used_survey
    cmd=(0,0,0,1)
    half,wide=(1.10,.46) if case.bike else (2.5,1.04)
    if not place(car,s,case.scene):
        return finish('unsupported start')
    hitch={'hitch':.2891266,'hitch164':.164,'hitch270':.270,'hitch600':.600}.get(case.fault)
    # A recorded schedule supplies only intervals, never future poses,
    # traffic or decisions. Do not fill a truncated trace with random dt.
    clock_samples=iter(intervals) if intervals is not None else None
    if clock_samples is not None and hitch:
        raise ValueError('choose recorded intervals or a synthetic interruption')
    suspended=None
    with redirect_stdout(log):
        while s.t<limit:
            dt=rng.uniform(.026,.041) if clock_samples is None else next(clock_samples,None)
            if dt is None:
                return finish('timing exhausted')
            if not math.isfinite(dt) or dt<=0:
                raise ValueError('invalid frame interval')
            prev=s
            if hitch and s.seq==65:
                dt=hitch
            if dt>=NEUTRAL_AFTER:
                # The game advances with delayed controls, but no intervening
                # observation reaches the driver. Model the neutral watchdog.
                if dt>=LEASE_LIMIT:
                    return finish('observer expired')
                car.step(cmd,NEUTRAL_AFTER)
                s=car.step((0,0,0,0),dt-NEUTRAL_AFTER)
                s=car.state=replace(s,seq=prev.seq+1,dt=dt)
                suspended=prev.t
                sensor.pending=sensor.batch=sensor.scan=None
                sensor.token+=1
            else:
                s=car.step(cmd,dt)
            if genes is not None:
                side=abs(s.vy*s.fx-s.vx*s.fy)
                if s.speed>6 and side>.1*s.speed:
                    style['slip_s']+=dt
                if s.speed>20:
                    style['fast_s']+=dt
                if s.planar<.3 and s.t>1 and math.hypot(s.x-first.gx,s.y-first.gy)>4:
                    style['stuck_s']+=dt
                style['brake_s']+=dt*(cmd[2]>.05)
                style['throttle_s']+=dt*(cmd[1]>.05)
            if sensor.posts is not None and sensor.posts.contact(prev,s,half,wide):
                record_contact(rec,s,'static','unknown',{})
                return finish('survey post contact')
            if not place(car,s,case.scene):
                rec['support_loss']=support_loss(case.scene,s,half,wide)
                return finish('off deck')
            s=car.state
            clock.t=s.t
            p=complex(s.x,s.y)
            f=complex(s.fx,s.fy)
            rec['path']+=math.hypot(s.x-prev.x,s.y-prev.y)
            rec['peak']=max(rec['peak'],s.planar)
            rec['reverse']+=int(s.speed<-.14)
            held=(s.t if held is None else held) if s.planar<.14 else None
            hits=[]
            for b in bodies:
                q0,g0=b.p,b.f
                was=b.visible
                if hasattr(b,'follow'):
                    b.follow(prev,half,wide,bodies)
                b.advance(s.t,dt)
                if not was:
                    q0=b.p
                if not b.visible or abs(b.z-s.z)>2:
                    continue
                q=(b.p-p)/f
                if not b.kind and (b.f/f).real>.84 and abs(q.imag)<6.6:
                    if 6<q.real<22 and abs(q.imag)<3 and abs(b.velocity)>2:
                        leads.add(b.key)
                    if b.key in leads and -12<q.real< -6:
                        passed.add(b.key)
                if abs(q)<12:
                    point=p if overlap(p,f,half,wide,b) else None
                    if point is None and abs(b.p-q0)+s.planar*dt>.3:
                        before=complex(prev.x,prev.y)
                        # Check intermediate relative positions to catch a
                        # narrow object crossed during a long render frame.
                        n=math.ceil((abs(b.p-q0)+abs(p-before))/.28)
                        for k in range(1,n):
                            sample=p+(before-p+b.p-q0)*k/n
                            if overlap(sample,f,half,wide,b):
                                point=sample
                                break
                    if point is not None:
                        hits.append((b,replace(b,p=q0,f=g0,visible=was),point))
            if hits:
                reason=impacts(car,prev,sensor,hits,rec,half,wide)
                if reason:
                    return finish(reason)
                s=car.state
                rec['path']+=math.hypot(s.x-prev.x,s.y-prev.y)-abs(p-complex(prev.x,prev.y))
            if observed is not None:
                observed.update(s,bodies)
            if case.fault=='takeover' and s.t>=2.2:
                rec['intervention']=True
                return finish('manual')
            # On G02 the marker disappeared at 2.55 m horizontal
            # separation. After loss the actuator only brakes, except for
            # a tagged neutral check at rest inside the original gate.
            if case.fault=='pinloss' and (loss is not None or
                    math.hypot(s.x-first.gx,s.y-first.gy)<=2.55):
                if loss is None:
                    loss=s.t
                    rec['pin_loss']=round(loss,3)
                s=replace(s,gx=0,gy=0,gz=0)
                if not permitted((first.gx,first.gy,first.gz),(s.x,s.y,s.z),s.planar):
                    return finish('goal changed')
            if not owned(first,s):
                return finish('ownership')
            scan=sensor.observe(s)
            if s.seq-scan[0]>5:
                cmd=(0,0,0,0)
                policy.park_interrupted()
                continue
            if advisor is not None:
                advisor(policy.driver,s)
            try:
                result=policy.tick(s,first,scan,s.t)
            except ValueError as exc:
                return finish(str(exc))
            label=result[4]
            probe=label in ('check-park','arrived')
            neutral=probe and not s.air and parked((first.gx,first.gy,first.gz),
                                                   (s.x,s.y,s.z),s.planar)
            controls=result[:4]
            if probe and any(controls):
                return finish('motion in parking probe')
            if probe and not neutral:
                controls=(0,0,0,1)
            if loss is not None:
                controls=braking(s.speed,s.t-loss,neutral=neutral)
            if genes is not None:
                style['steer_tv']+=abs(cmd[0]-controls[0])
            if suspended is not None:
                if s.t-suspended>=LEASE_LIMIT:
                    return finish('lease expired')
                # Discard the first decision, as in the trip pad protocol.
                controls=(0,0,0,0)
                suspended=None
                neutral=False
                policy.park_interrupted()
            cmd=controls
            if probe and not (neutral and not any(cmd) and policy.park_ack(s)):
                policy.park_interrupted()
                label='park-wait'
            if sectors is not None:
                sectors.tick(policy.driver,s,cmd,label)
            if trace is not None:
                trace.append((s.t,s.x,s.y,s.z,s.speed,*cmd,label))
            rec['changes']=policy.changes
            if label=='hill-hold':
                rec.setdefault('hill_hold',round(s.t,3))
            if label=='arrived' and policy.completed:
                rec['arrived']=bool(held is not None and s.t-held>=.55 and
                                    math.hypot(s.x-first.gx,s.y-first.gy)<=4 and
                                    abs(s.z-first.gz)<=2 and s.t<=limit)
                return finish('arrived' if rec['arrived'] else 'terminal rejected')
        return finish('timeout')
