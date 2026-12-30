"""Deterministic offline dynamics. No controller, game or geometry I/O.

Vehicles consume the same normalized pad requests as the production driver.
After each tick the environment may replace vehicle.state with the projected
surface elevation, grade and contact velocity. Fixed parameters are fitted
to Hoon observations. The two-wheel branch is provisional.
"""
from collections import deque
from dataclasses import dataclass, replace
from math import asin, atan2, copysign, cos, exp, hypot, isfinite, sin, sqrt


def pedal(u):
    # Measured mapping of a quantized 8-bit trigger to the game's pedal.
    return min(1.,max(0.,(round(255*u)-30)/225))


@dataclass(frozen=True)
class Handling:
    drive: tuple
    steering_gain: float
    turn_grip: float
    drive_grip: float
    drag: float
    up: tuple=(16.2,21.3,27.1,36.)
    down: tuple=(11.7,18.3,25.6,31.)


# Acceleration by gear in m/s² before drag. High gear extrapolated.
HOON=Handling((0.,11.7,9.,6.5,4.5,3.6),.248,11.,10.8,1.32)
# Retain the five-speed reference for historical regressions. Independent
# 1800 kg human runs put fifth gear near 1.0 m/s² net and sixth near .7.
# Above the recorded band use diminishing drive, not unlimited pull.
HOON_SIX=Handling((0.,11.0,8.,5.7,3.9,2.36,2.01),.248,11.,10.8,1.32,
                  (14.6,20.3,26.1,31.4,35.1),(11.7,18.3,24.3,29.1,33.5))
# D2 is a passive motorcycle trace. Torque interruptions under sustained
# drive suggest shift speeds. They do not identify actual internal gears.
BIKE=Handling((0.,13.4,7.9,6.,4.2,2.9),.285,10.,12.8,1.5,
              (12.8,19.,25.,29.8),(8.5,13.5,19.,27.))


class Vehicle:
    """One episode. All state is instance-local. Positive steer means right."""
    def __init__(self, initial_drive_State, bike=False, seed=42, *, handling=None, drift=False,
                 pedal_gate_s=0.):
        if not isfinite(pedal_gate_s) or pedal_gate_s<0:
            raise ValueError("invalid initial pedal gate")
        self.pedals_ready=initial_drive_State.t+pedal_gate_s
        self.state=initial_drive_State
        self.bike=bike
        self.seed=seed
        self.model=handling or (BIKE if bike else HOON)
        self.wheel=0.
        self.yaw=0.
        self.lean=0.
        self.drift=drift and not bike
        self.lock_time=0.
        self.regrip=0.
        self.rotating=False
        self.slip=0.
        self.shift=0.
        self.downshift=False
        self.commands=deque()
        self.command=(0.,0.,0.,0.)
        self.traction=1.
        self.delay=.052
        self.power=0.
        self.pressure=0.
        self.freewheel=False

    def step(self,controls,dt):
        if not 0<dt<=.5 or len(controls)!=4 or not all(map(isfinite,controls)):
            raise ValueError("invalid simulation input")
        if not -1<=controls[0]<=1 or any(u<0 or u>1 for u in controls[1:]):
            raise ValueError("out-of-range pad request")
        s=self.state
        self.commands.append((s.t+self.delay,tuple(controls)))
        # Sample at the midpoint of this interval. No future command can
        # pre-empt an earlier one, even during delayed observation.
        while self.commands and self.commands[0][0]<=s.t+.5*dt:
            self.command=self.commands.popleft()[1]
        stick,gas,brake,hand=self.command
        gas,brake=pedal(gas),pedal(brake)
        # Some launches inhibit pedal delivery for seconds. Steering was
        # still observed. Let the caller inject a measured startup interval.
        if s.t+dt<self.pedals_ready:
            gas=brake=0.
        h=atan2(s.fy,s.fx)
        u=copysign(s.planar,s.speed)
        v=abs(u)
        gear=int(s.gear)
        downhill=max(0.,-s.fz) if self.bike and s.mass==380 else 0.
        # The bike coasted downhill after a neutral release in G02.
        # Distinguish freewheeling from an in-gear lift at cruising speed.
        steep=downhill>=.14
        if gas or brake or u<0 or (not steep and v<.12):
            self.freewheel=False
        elif steep and (hand>.5 or gear<=0) and v<4.:
            self.freewheel=True
        creep=hand>.5 and steep and u>=0
        rolling=creep or (self.freewheel and hand<=.5 and steep)
        if rolling:
            gear=1
        if gear<=0 and (u>.1 or (gas>0 and u>=0)):
            if self.bike or len(self.model.drive)>6:
                gear=1+sum(v>x for x in self.model.up)
            else:
                gear=1+int(v>14.3)+int(v>20.3)+int(v>26.8)
        if u<0 or (u==0 and brake>0):
            gear=0
        self.shift=max(0.,self.shift-dt)
        if gear>0:
            top=len(self.model.drive)-1
            gear=min(top,gear)
            if gear<top and v>self.model.up[gear-1]:
                gear+=1
                self.downshift=False
                self.shift=.28 if self.bike else (.31 if gear==2 else .245)
            elif gear>1 and v<self.model.down[gear-2]:
                gear-=1
                self.downshift=True
                self.shift=(.42 if gear==1 else .24) if self.bike else .19
        drag=self.model.drag
        self.power+=(gas-self.power)*(1-exp(-dt/.065))
        self.pressure+=(brake-self.pressure)*(1-exp(-dt/.065))
        grip=max(.2,self.traction)
        # Historical pad pulses showed a brief loss of speed and sustained
        # yaw after handbrake release. Model only the measured car regime.
        if self.drift:
            rotating=u>5 and hand>.5 and abs(self.wheel)>.10
            if rotating:
                self.lock_time=min(.65,self.lock_time+dt)
            else:
                if self.rotating:
                    self.regrip=.055+.30*self.lock_time
                self.lock_time*=exp(-dt/.82)
                if self.lock_time<.006:
                    self.lock_time=0.
            self.rotating=rotating
            self.regrip=max(0.,self.regrip-dt)
            if u<=0:
                self.regrip=self.lock_time=0.
        if hand>.5 and downhill>.06 and u>=0:
            # Pitch was -.115 and -.121 at supported holds, -.168 at
            # sustained creep. The .14 breakaway is an interpolation.
            # Limit braking force and ease into the observed rolling speed.
            # Measured deceleration strengthens below about 2 m/s.
            fade=.65*max(0.,min(1.5,v-2.))
            limit=max(1.,4.1-7.2*(downhill-.015)-fade)*grip
            target=.19 if creep else 0.
            acc=max(-limit,(target-u)*(1-exp(-5.*dt))/dt)
        elif hand>.5:
            decel=(4.1 if self.bike else 4.8 if self.rotating else 3.6)*grip
            # In the manual Hoon trace the brake stays fully applied
            # with the handbrake held. Do not erase service braking or
            # add the two forces. Only applies to recorded combinations,
            # which remain prohibited by the live actuator.
            if not self.bike and u>0 and brake>0 and not gas:
                decel=max(decel,drag+min(7.6+.12*v,24*self.pressure)+9.8*s.fz)
            acc=-copysign(decel,u)
        elif self.freewheel:
            # Effective rolling resistance from the zero-pedal coast.
            acc=-.87
        elif self.regrip:
            acc=-min(10.8,6+13*self.lock_time)*grip
        elif gear<=0 and self.bike:
            # Walking the motorcycle backward has a much lower drive force
            # than car reverse. No backdrive on a released pedal.
            acc=-(.47+1.7*self.pressure) if brake else .32+min(5.,10*gas)
        elif gear<=0:
            acc=.32+min(10.,26*gas)-min(10.,26*brake)
        elif self.bike:
            drive=self.model.drive[gear]*self.power
            if gear==1:
                # Low-speed launch is force limited even under full drive.
                # Partial throttle still delivers substantial acceleration.
                drive=min(drive,5.6+1.2*v)
                drag*=min(1.,.70+max(0.,v-3)*.15)
            # Brake readback persisted across a short loss of measured
            # deceleration after each low-gear downshift in bike8b.
            fade=.06 if self.shift and self.downshift else 1.
            acc=(0. if self.shift else drive)-drag-fade*min(8.8,12*self.pressure)
        else:
            drive=self.model.drive[gear]
            if self.model==HOON_SIX and gear==6:
                # No observations beyond 38 m/s. Keep that tail explicit.
                drive-=min(.69,.13*max(0.,v-38))
            acc=(0. if self.shift else drive*self.power)-drag-min(7.6+.12*v,24*self.pressure)
        if hand<=.5:
            acc-=9.8*s.fz
        acc=max(-11.8*grip,min(self.model.drive_grip*grip,acc))
        speed=u+acc*dt
        if not rolling and (hand>.5 or (gear<=0 and not brake) or (gear>0 and not gas)):
            if u*speed<=0 or abs(speed)<.012:
                speed=0.
        if (gear<=0 and speed>0) or (gear>0 and speed<0):
            speed=0.
        if self.bike and speed<0:
            # No evidence for unlimited reverse acceleration. Bound the
            # walking model beyond the observed 2–2.3 m/s reverse range.
            speed=max(-3.,speed)
        mid=.5*(speed+u)
        # Stick response, then finite yaw response. Keep low-speed steering
        # through a direction change but reverse yaw as longitudinal speed flips.
        request=-copysign((max(0.,min(1.,abs(stick))-.36)/.64)**1.8,stick)
        gain=min(self.model.steering_gain,max(.058,.331-.0096*v))
        slow=0.
        if self.bike:
            # Below walking/jogging speed the observed steering law is
            # close to linear above a 40% stick threshold. Blend out the
            # low-speed estimate where direct entry data ends.
            slow=min(1.,max(0.,(6.-v)/2.8))
            crawl=-copysign(max(0.,abs(stick)-.40)/.60,stick)
            request+=(crawl-request)*slow
            low_gain=.44 if mid>=0 else .84*min(1.,max(0.,(v-.45)/.50))
            gain+=(low_gain-gain)*slow
        self.wheel+=(request-self.wheel)*(1-exp(-dt/(.115-.015*slow)))
        target=self.wheel*gain*mid
        if self.bike:
            self.lean+=(target*mid-self.lean)*(1-exp(-dt/.125))
            if abs(mid)>3:
                target+=(self.lean/mid-target)*(1.-slow)
        cap=self.model.turn_grip*grip*sqrt(max(.20,1.-(acc/(14*grip))**2))/max(1.,abs(mid))
        if self.lock_time:
            # Unloaded rear wheels allow the body to yaw faster than
            # the velocity vector rotates. Countersteering damps the yaw.
            cap+=18*grip*self.lock_time/max(1.,abs(mid))
            target*=1+.85*self.lock_time
            target-=1.95*self.slip*min(1.,self.lock_time*6)
        target=max(-cap,min(cap,target))
        prior=self.yaw
        self.yaw+=(target-self.yaw)*(1-exp(-dt/(.15-.05*slow if v<16 else .10)))
        if not mid:
            prior=self.yaw=0.
        turn=.5*(self.yaw+prior)*dt
        # Signed velocity direction relative to heading. During a slow
        # turn the front of the car travels inward, at speed the tail slips.
        lateral=self.yaw*(1.2/max(3.,v)-.009*v)
        if self.bike:
            # Approximate the observed reference point's off-axis velocity
            # from yaw. This is distinct from tyre slip at the contact patch.
            lateral=atan2(.82*self.yaw,max(.4,abs(mid)))
            if mid<0:
                # During backpedalling the reference point can move sideways
                # before yaw starts. Resolve the measured lateral velocity
                # against total planar speed as the bike picks up speed.
                lateral=asin(max(-.8,min(.8,.82*self.yaw/max(.4,abs(mid)))))
                share=min(1.,max(0.,(1.25-v)/.50))
                lateral+=(-.46*self.wheel-lateral)*share
        if mid<0:
            lateral=-lateral
        tau=.075
        if self.lock_time:
            lateral=max(-.45,min(.45,lateral-.59*self.yaw*self.lock_time))
            tau+=min(1.,self.lock_time*7)*(.37-.075)
        old=self.slip
        self.slip+=(lateral-self.slip)*(1-exp(-dt/tau))
        travel=h+.5*(turn+old+self.slip)
        h+=turn
        nz=s.fz
        planar=sqrt(max(0.,1.-nz*nz))
        self.state=replace(s,seq=s.seq+1,t=s.t+dt,dt=dt,
            x=s.x+mid*dt*cos(travel),y=s.y+mid*dt*sin(travel),
            z=s.z+mid*dt*nz,fx=planar*cos(h),fy=planar*sin(h),
            vx=speed*cos(h+self.slip),vy=speed*sin(h+self.slip),
            vz=speed*nz,gas=gas,brake=brake,gear=gear,
            centered=float(abs(self.wheel)<.001))
        return self.state


def heading_error(a,b):
    """Signed difference between forward bearings, robust at north wrapping."""
    return atan2(a.fy*b.fx-a.fx*b.fy,a.fx*b.fx+a.fy*b.fy)


def segments(rows):
    """Never carry unobserved inputs across frame loss or render stalls."""
    run=[]
    for s,controls,_ in rows:
        if run and (s.seq!=run[-1][0].seq+1 or not 0<s.dt<=.14
                    or abs(s.t-run[-1][0].t-s.dt)>.00001):
            yield run
            run=[]
        run.append((s,controls))
    if run:
        yield run


def windows(segment,horizon,*,bike=False,pedal_gate_s=0.,handling=None):
    """Free forecast within each window, conditioned on measured pitch.

    Reset pose and gear at the boundary while retaining only the simulated
    history of controls, filter state and shift time. No pose corrections
    are made inside a forecast. Exclude stationary-only windows.
    """
    from math import degrees
    vehicle=Vehicle(segment[0][0],bike=bike,pedal_gate_s=pedal_gate_s,handling=handling)
    t0=vehicle.state.t
    peak=0.
    yaw=pedals=elapsed=0.
    for (s,cmd),(target,_) in zip(segment,segment[1:]):
        prev=vehicle.state
        vehicle.state=replace(prev,fz=s.fz)
        out=vehicle.step(cmd,target.dt)
        peak=max(peak,s.planar,target.planar)
        yaw+=abs(degrees(heading_error(out,prev)-heading_error(target,s)))
        pedals+=(abs(out.gas-target.gas)+abs(out.brake-target.brake))*target.dt
        elapsed+=target.dt
        if target.t-t0>=horizon:
            if peak>(.5 if bike else 2.):
                yield dict(position_m=hypot(out.x-target.x,out.y-target.y),
                           speed_mps=abs(out.speed-target.speed) if bike else abs(out.planar-target.planar),
                           heading_deg=abs(degrees(heading_error(out,target))),
                           yaw_rate_dps=yaw/elapsed,pedal_l1=pedals/elapsed)
            vehicle.state=target
            t0=target.t
            peak=yaw=pedals=elapsed=0.


def stops(segment,*,bike=False,handling=None):
    """Final approach distance from the last 8 m/s crossing to first rest.

    Only consider a measured rest held for at least 550 ms. Accumulate
    simulated distance to the same 0.14 m/s threshold within this recorded
    window. Retain a missing stop explicitly instead of extrapolating.
    """
    start=rest=None
    for i,(s,_) in enumerate(segment):
        if s.planar>=8:
            start=i
        if s.planar>=.14:
            rest=None
            continue
        if rest is None:
            rest=i
        if start is None or s.t-segment[rest][0].t<.55:
            continue
        if segment[rest][0].t-segment[start][0].t<=4:
            warm=start
            while warm>0 and segment[start][0].t-segment[warm][0].t<.8:
                warm-=1
            vehicle=Vehicle(segment[warm][0],bike=bike,handling=handling)
            actual=estimate=0.
            stopped=False
            for j in range(warm,i):
                prior,cmd=segment[j]
                truth=segment[j+1][0]
                if j<=start:
                    vehicle.state=prior
                before=vehicle.state
                vehicle.state=replace(before,fz=prior.fz)
                pred=vehicle.step(cmd,truth.dt)
                if j<start:
                    continue
                if j<rest:
                    actual+=hypot(truth.x-prior.x,truth.y-prior.y)
                if not stopped:
                    estimate+=hypot(pred.x-before.x,pred.y-before.y)
                    stopped=pred.planar<.14
            yield actual,estimate if stopped else None
        start=None


def evaluate(groups,*,bike=False,pedal_gate_s=0.,handling=None):
    from math import ceil
    from statistics import mean, median
    def summary(values):
        if not values:
            return None
        return dict(median=round(median(values),4),mae=round(mean(values),4),
                    p95=round(sorted(values)[ceil(.95*len(values))-1],4))
    runs=[segment for rows in groups for segment in segments(rows)]
    result=dict(segments=len(runs),rows=sum(map(len,runs)))
    for horizon in (1,3):
        samples=[x for i,segment in enumerate(runs)
                 for x in windows(segment,horizon,bike=bike,handling=handling,
                                  pedal_gate_s=pedal_gate_s if i==0 else 0.)]
        metrics={k:summary([a[k] for a in samples]) for k in samples[0]} if samples else {}
        result[f'{horizon}s']=dict(n=len(samples),**metrics)
    braking=[p for segment in runs for p in stops(segment,bike=bike,handling=handling)]
    result['stops']=dict(n=len(braking),missed=sum(y is None for _,y in braking),
                         distance_m=summary([abs(x-y) for x,y in braking if y is not None]))
    if bike:
        result['stops']['approaches']=[
            dict(observed_m=round(x,4),predicted_m=None if y is None else round(y,4))
            for x,y in braking]
    return result


def bike_commands(rows):
    """Evaluate a single 380-mass bike session using timed pad requests.

    A long initial readback delay is supplied as an environment condition.
    Never condition subsequent steps on measured pedals or steering.
    """
    if not rows or any(s.mass!=380 for s,*_ in rows):
        raise ValueError('expected 380-mass motorcycle')
    first=rows[0][0]
    request=next((s.t for s,c,_ in rows if pedal(c[1]) or pedal(c[2])),None)
    onset=next((s.t for s,_,_ in rows if s.gas or s.brake),None)
    if request is None or onset is None or request>onset:
        raise ValueError('expected a pedal command followed by readback')
    gate=onset-first.t if onset-request>.14 else 0.
    result=evaluate([rows],bike=True,pedal_gate_s=gate)
    result.update(pedal_latency_s=round(onset-request,4),pedal_gate_s=round(gate,4))
    # Free prediction of the complete short reverse manoeuvre. Include
    # launch and braking even when there are few moving one-second windows.
    if result['segments']==1 and min(s.speed for s,*_ in rows)<-.5 and max(
            s.speed for s,*_ in rows)<.14:
        run=next(segments(rows))
        vehicle=Vehicle(first,bike=True,pedal_gate_s=gate)
        for (s,c),(target,_) in zip(run,run[1:]):
            vehicle.state=replace(vehicle.state,fz=s.fz)
            out=vehicle.step(c,target.t-s.t)
        result['reverse']=dict(observed_turn_rad=round(heading_error(target,first),4),
                               predicted_turn_rad=round(heading_error(out,first),4),
                               position_error_m=round(hypot(out.x-target.x,out.y-target.y),4))
    return result


def bike_hold(rows):
    """Last continuous handbrake command, with the previous inputs warmed.

    Keep the measured pitch through the forecast. A crossing below .14 m/s
    counts only while sustained and is never an arrival classification.
    """
    from statistics import mean
    last=max(i for i,(_,cmd,_) in enumerate(rows) if cmd[3]>.5)
    first=last
    while first and rows[first-1][1][3]>.5:
        first-=1
    start=rows[first][0]
    if start.mass!=380 or last==first:
        raise ValueError('expected a motorcycle handbrake interval')
    warm=max(0,first-19)
    vehicle=Vehicle(rows[warm][0],bike=True)
    errors=[]
    actual=predicted=None
    for i in range(warm,last):
        s,cmd,_=rows[i]
        target=rows[i+1][0]
        dt=target.t-s.t
        if target.seq!=s.seq+1 or not 0<dt<=.5:
            raise ValueError('missing handbrake input')
        vehicle.state=s if i<=first else replace(vehicle.state,fz=s.fz)
        out=vehicle.step(cmd,dt)
        if i<first:
            continue
        errors.append(abs(target.planar-out.planar))
        if target.planar>=.14:
            actual=None
        elif actual is None:
            actual=target.t
        if out.planar>=.14:
            predicted=None
        elif predicted is None:
            predicted=out.t
    def report(state,begin):
        held=0. if begin is None else state.t-begin
        return dict(distance_m=round(hypot(state.x-start.x,state.y-start.y),3),
                    final_mps=round(state.planar,3),held_s=round(held,3))
    return dict(first_seq=start.seq,duration_s=round(target.t-start.t,3),
                observed=report(target,actual),predicted=report(out,predicted),
                speed_mae_mps=round(mean(errors),4))


def bike_coast(path,last):
    """G02 zero-pedal coast up to the later unexplained hard braking.

    The passive observer did not record the handbrake. Release is inferred.
    """
    import csv
    from statistics import mean
    poses=[]
    with path.open() as stream:
        for row in csv.reader(stream):
            seq=int(row[0])
            if seq<29206:
                continue
            if seq>29635:
                break
            if (seq!=29206+len(poses) or row[3]!=last.car or any(map(float,row[14:18]))):
                raise ValueError('unexpected passive coast')
            x,y,z,vx,vy,vz,fx,fy,fz=map(float,row[4:13])
            poses.append(replace(last,seq=seq,t=float(row[1]),x=x,y=y,z=z,
                                 vx=vx,vy=vy,vz=vz,fx=fx,fy=fy,fz=fz))
    if len(poses)!=430 or hypot(poses[0].x-last.x,poses[0].y-last.y)>.5:
        raise ValueError('missing passive coast')
    vehicle=Vehicle(poses[0],bike=True)
    errors=[]
    peak=0.
    for s,target in zip(poses,poses[1:]):
        vehicle.state=replace(vehicle.state,fz=s.fz)
        out=vehicle.step((0.,0.,0.,0.),target.t-s.t)
        peak=max(peak,out.planar)
        errors.append(abs(target.planar-out.planar))
    return dict(duration_s=round(target.t-poses[0].t,3),
                peak_observed_mps=round(max(p.planar for p in poses),3),
                peak_predicted_mps=round(peak,3),speed_mae_mps=round(mean(errors),4))


def bike_trace(folder):
    """Load only the bookmarked observer window, without any mod code."""
    import csv
    from drive import State
    first,last=[next(csv.reader((folder/f'highway.{suffix}').read_text().splitlines()))
                for suffix in ('first','last')]
    path=folder/'game/bin/x64/plugins/cyber_engine_tweaks/mods/Bench/trace.csv'
    data=[]
    with path.open() as stream:
        for row in csv.reader(stream):
            if not int(first[0])<=int(row[0])<=int(last[0]):
                continue
            if (len(row)!=21 or row[3]!=first[3] or int(row[0])!=int(first[0])+len(data)
                    or (not data and row!=first) or (row[0]==last[0] and row!=last)):
                raise ValueError('bike observer window changed')
            raw=list(map(float,row[4:]))
            if (not all(map(isfinite,raw)) or not 0<=raw[10]<=1 or not 0<=raw[11]<=1):
                raise ValueError('invalid bike readback')
            # No gear, handbrake, lean or steering telemetry in this schema.
            s=State(int(row[0]),'bike',row[3],float(row[1]),float(row[2]),
                    *raw[:12],-1,1.,0.,380.,*raw[14:17])
            if data and (not s.t>data[-1][0].t or abs(s.t-data[-1][0].t-s.dt)>.00001):
                raise ValueError('invalid bike timestamps')
            data.append((s,bool(raw[12])))
    if not data or data[-1][0].seq!=int(last[0]):
        raise ValueError('missing bike observer interval')
    return data


def bike_response(data):
    """One-second signed-speed errors conditioned on actual pedal readback.

    The observer records effective pedals after input delivery. Map those
    values to nearest raw trigger counts, bypass the pad delay, and use
    no inferred steering, handbrake or vehicle-control commands.
    """
    from statistics import mean,median
    def stats(values):
        return dict(n=len(values),mae_mps=round(mean(values),4) if values else None,
                    median_mps=round(median(values),4) if values else None)
    vehicle=None
    errors=[]
    native_errors=[]
    arm=[]
    reverse=[]
    for i,((origin,native),(target,next_native)) in enumerate(zip(data,data[1:])):
        dt=target.t-origin.t
        if dt>.14:
            vehicle=None
            continue
        if i>0 and dt<=.075 and origin.t-data[i-1][0].t<=.075:
            prev=data[i-1][0]
            yaw=heading_error(target,prev)/(target.t-prev.t)
            if abs(yaw)>.15 and abs(origin.speed)>1:
                lateral=origin.vy*origin.fx-origin.vx*origin.fy
                arm.append(lateral/yaw)
                if origin.speed<0:
                    reverse.append(abs(yaw/origin.speed))
        if vehicle is None:
            vehicle=Vehicle(origin,bike=True)
            vehicle.delay=0.
            start=origin.t
            top=0.
            active=native
        active=active and next_native
        top=max(top,target.planar)
        vehicle.state=replace(vehicle.state,fz=origin.fz)
        cmd=(0.,(target.gas*225+30)/255,(target.brake*225+30)/255,0.)
        pred=vehicle.step(cmd,dt)
        if target.t-start>=1:
            if top>.5:
                delta=abs(pred.speed-target.speed)
                errors.append(delta)
                if active:
                    native_errors.append(delta)
            vehicle.state=target
            start=target.t
            top=0.
            active=next_native
    return dict(rows=len(data),moving=stats(errors),native_active=stats(native_errors),
                median_lateral_arm_m=round(median(arm),3) if arm else None,
                median_reverse_curvature=round(median(reverse),3) if reverse else None)
