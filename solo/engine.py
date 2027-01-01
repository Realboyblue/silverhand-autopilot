"""One trip owns one revocable output. Decisions use the original 3-D pin."""
from pathlib import Path
from dataclasses import dataclass, replace
import json
import math
from concurrent.futures import ProcessPoolExecutor
import multiprocessing as mp
import socket
from select import select as readable
import sys
import time
import traceback

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from drive import state, State, identity, read_frame, Stop
from terminal_brake import parked as parked_at_goal
from transport import timing, FRAME, SOCKET, TRIP_FIELDS, require_destination, rolling_pose, StaleFrame, NEUTRAL_AFTER, LEASE_LIMIT
from network import Network
from routes import select, link_merges
from pilot import Pilot
from corridor import stopping
from style import Profile
from intent import tour
from pursuit import interceptors,roadblock
import os
from departure import survey, exits, plan as turnaround, Departure, open_pose
from departure import UnsupportedPin, Disconnected, ENTRY_TOLERANCE

REQUEST=FRAME.with_name('request')
RESPONSE=FRAME.with_name('response')


def publish(token,seq,event):
    tmp=RESPONSE.with_suffix('.new')
    tmp.write_text(f'{token} {seq} {event} {token}\n')
    tmp.replace(RESPONSE)


class Controller:
    def __enter__(self):
        self.generation=0
        self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        try:
            self.sock.settimeout(.16)
            self.sock.connect(SOCKET)
            if self.sock.recv(16)!=b'armed':
                raise ValueError('arm rejected')
        except BaseException:
            self.sock.close()
            raise
        return self

    def poll(self,ack=None):
        # Only the pad can advance this fence. Never upgrade an in-flight
        # decision to a new generation after it was calculated.
        while readable([self.sock],[],[],0 if ack is None else .014)[0]:
            msg=self.sock.recv(64)
            if not msg:
                raise BrokenPipeError('lease closed')
            if msg==f'reset {self.generation+1}'.encode():
                self.generation+=1
                return False
            if not msg.startswith(b'park '):
                raise ValueError('invalid actuator response')
            if ack is not None and msg==f'park {ack}'.encode():
                return True
        return False

    def submit(self,seq,stamp,values,park=False,*,survey=False,slide=False):
        if survey and (park or any(values)):
            raise ValueError('recovery observation must be neutral')
        packet=f'{seq} {stamp} {" ".join(map(str,values))} {self.generation}'
        if slide:
            if park or survey or values[1:]!=(1.,0,1):
                raise ValueError('invalid powered turn')
            packet+=' slide'
        self.sock.sendall((packet+(' park' if park else ' survey' if survey else '')).encode())
        if timing:
            timing("submit",seq,self.generation,*values,int(survey),int(park))
        return not park or self.poll(seq)

    def __exit__(self,*exc):
        self.sock.close()


class Recorder:
    """Alternative output for disarmed evaluation of a recorded drive."""
    def __enter__(self):
        self.frames=[]
        return self

    generation=0

    def poll(self):
        pass

    def submit(self,seq,stamp,values,park=False,*,survey=False,slide=False):
        self.frames.append((seq,stamp,values))
        return True

    def __exit__(self,*exc):
        pass


def owned(start,s):
    if s.car!=start.car or s.epoch!=start.epoch or s.seq<start.seq:
        return False
    if identity(s)==identity(start):
        return True
    return (not any((s.gx,s.gy,s.gz)) and s.planar<8 and
            abs(s.z-start.gz)<2 and math.hypot(s.x-start.gx,s.y-start.gy)<5.5)


def consistent_heading(a,b):
    # Preserve the pitch veto. Comparing just the unnormalised horizontal
    # projection rejects unchanged headings on grades above 14 percent.
    x=(a.fx,a.fy,a.fz)
    y=(b.fx,b.fy,b.fz)
    scale=math.hypot(*x)*math.hypot(*y)
    return .8<scale<1.2 and sum(u*v for u,v in zip(x,y))>=.98*scale


def frame():
    # CET opens with truncate before writing the next frame. Wait only for
    # that empty interval, never reuse a previous sample or retry OFF.
    # A render hitch can span the write (129 ms observed on N02).
    # This reader is for stationary arm and planning checks only.
    until=time.monotonic()+.15
    while time.monotonic()<until:
        raw=read_frame()
        if raw:
            return state(raw)
    raise ValueError('no frame')


def requested(token):
    return REQUEST.read_text().split()[:1]==[token]


def combat_loss(s,old):
    try:
        seq,epoch,car,t,hp,before,echo=FRAME.with_name('combatLoss').read_text().split()
        return (seq==echo==str(s.seq) and (epoch,car)==(s.epoch,s.car)
                and (float(t),float(hp),float(before))==(s.t,s.hp,old.hp))
    except (OSError,ValueError):
        return False


def capture_file(name,suffix='',sync=False):
    return open(name+suffix if name else os.devnull,'x' if name else 'w',
                buffering=1 if sync else -1)


class MovingStart(ValueError):
    """The current pose no longer admits a forward handoff."""


def rolling_position(first,s,pilot):
    """Localize only along the contiguous beginning of the selected road."""
    if (identity(s)!=identity(first) or s.seq<first.seq or s.hp<first.hp
            or not 0<=s.t-first.t<=2.
            or not rolling_pose(s.vx,s.vy,s.fx,s.fy,s.air,s.dt)):
        raise MovingStart('moving start invalidated')
    elapsed=s.t-first.t
    reach=max(first.planar,s.planar)*elapsed+3*elapsed**2+1.
    p=complex(s.x,s.y)
    if abs(p-complex(first.x,first.y))>reach:
        raise MovingStart('vehicle moved beyond preview')
    r=pilot.road
    # A nearby ramp or the return leg of a hairpin cannot stand in for
    # progress on this road. Keep the station near the travel estimate.
    estimate=round((first.planar+s.planar)*.5*elapsed)
    start=max(0,estimate-6)
    end=min(pilot.end,estimate+8)
    if start>end:
        raise MovingStart('passed end of route')
    i=min(range(start,end+1),key=lambda j:abs(r.p[j]-p))
    local=(p-r.p[i])/r.f[i]
    if (abs(local.real)>1.5 or abs(local.imag)>2.4
            or (complex(s.fx,s.fy)/r.f[i]).real<.94
            or abs(s.z-.42-r.deck[i])>1.25 or pilot.end-i<stopping(s.planar)+3):
        raise MovingStart('no aligned forward runout')
    return i


def observe_start(req,first,pilot):
    """Measure the road while coasting. No controller is connected yet."""
    deadline=time.monotonic()+.55
    seen=None
    while time.monotonic()<deadline:
        if REQUEST.read_text().split()!=req or Path('cancel').exists() or Path('alert').exists():
            return False
        raw=read_frame(live=True)
        if not raw or raw[0]==seen:
            time.sleep(.002)
            continue
        seen=raw[0]
        s=state(raw)
        i=rolling_position(first,s,pilot)
        pilot.c.request_survey(s,i)
        try:
            sample=FRAME.with_name('road').read_text()
        except FileNotFoundError:
            continue
        if pilot.c.accept(s,sample) and pilot.c.rows:
            return True
    raise MovingStart('no current road survey')


def drive(token,first,policy,name,backend=Controller):
    with (capture_file(name,sync=True) as log,capture_file(name,'.scan') as beams,
          backend() as writer):
        s=frame()
        if token.endswith('-roll'):
            policy.driver.i=rolling_position(first,s,policy.driver)
        elif not owned(first,s) or math.dist((first.x,first.y,first.z),(s.x,s.y,s.z))>.32:
            raise ValueError('stale launch')
        prev=s.seq
        last_scan=None
        start=time.monotonic()
        print("wall",*(k for k in vars(first) if k!="assist"),"u","steer","rt","lt","hand","phase","clear","rear","assist",file=log)
        generation=writer.generation
        while time.monotonic()-start<605 or policy.hill_hold or policy.physical_stop is not None:
            writer.poll()
            if not requested(token):
                return 'hand'
            try:
                raw=read_frame(live=True)
            except StaleFrame:
                raw=None
            if not raw or int(raw[0])==prev:
                time.sleep(.001)
                continue
            s=state(raw)
            stamp=time.monotonic()
            if timing:
                timing("receive",s.seq,s.dt,s.gas,s.brake,s.gear,s.centered,s.speed,time.thread_time_ns())
            if s.seq<prev or not owned(first,s) or not requested(token):
                return 'hand'
            if generation!=writer.generation:
                generation=writer.generation
                policy.interrupt(s)
                print('reacquire',s.seq,generation,flush=True)
            prev=s.seq
            scan=list(map(float,FRAME.with_name("scan").read_text().split()))
            aimed=(len(scan)==36 and 2e9<scan[30]<3e9 and abs(scan[32])<=.025)
            if (len(scan)!=33 and not ((len(scan)==35 or aimed) and (
                    1e9<scan[30]<2e9 and (58<=scan[31]<=160 or scan[31]==200) or
                    2e9<scan[30]<3e9 and (58<=scan[31]<=280 or scan[31]==300)))) or not 0<=s.seq-scan[0]<=5 or not all(map(math.isfinite,scan)):
                continue
            if scan[0]!=last_scan:
                print(s.seq,*scan,file=beams)
                last_scan=scan[0]
            # The pad is already neutral on a long frame. Report only that
            # observation before rebuilding the corridor. A late rebuild
            # must never skip a live sample or send a second packet for it.
            slow=(generation and NEUTRAL_AFTER<=s.dt<LEASE_LIMIT
                  and s.planar>4 and not s.air and any((s.gx,s.gy,s.gz))
                  and (s.gx,s.gy,s.gz)==(first.gx,first.gy,first.gz))
            surveyed=slow and policy.can_survey(s) and time.monotonic()-stamp<=.025
            if surveyed:
                if not requested(token):
                    return 'hand'
                writer.submit(s.seq,stamp,(0,0,0,0),survey=True)
            if timing:
                timing("compute",s.seq,scan[0])
            steer,rt,lt,hand,label=policy.tick(s,first,scan,stamp-start)
            if not requested(token):
                return 'hand'
            if timing:
                timing("decide",s.seq,steer,rt,lt,hand,label,time.thread_time_ns())
            if time.monotonic()-stamp>.042:
                # Never submit a late command or claim its timestamp as fresh.
                policy.park_interrupted()
                print('late decision',s.seq,flush=True)
                continue
            probe=label in ('check-park','arrived')
            if surveyed:
                steer=rt=lt=hand=0
                ack=False
            elif slow and label=='resense' and not (steer or rt or hand):
                # A first observation without a recent prior pose still
                # requires the original, completed cold-start check.
                lt=0
                ack=writer.submit(s.seq,stamp,(0,0,0,0),survey=True)
            else:
                turn=getattr(getattr(policy,'driver',None),'slide',None)
                powered=bool(hand and rt and getattr(turn,'power_seq',None)==s.seq)
                ack=writer.submit(s.seq,stamp,(steer,rt,lt,hand),probe,slide=powered)
            if probe and not (ack and policy.park_ack(s)):
                policy.park_interrupted()
                label='park-wait'
            # Keep legacy column numbers for local playback tools.
            print(stamp-start,*(v for k,v in vars(s).items() if k!='assist'),s.speed,
                  steer,rt,lt,hand,label,min(scan[1:10]),min(scan[-3:]),s.assist,file=log)
            if getattr(policy,'result',None) in ('complete','fail'):
                print('practice',policy.kind,policy.entry,policy.result,policy.fault,policy.gates,flush=True)
                return 'arrived' if policy.result=='complete' else 'fail'
            if label=='arrived' and policy.completed:
                return label
            event='recovery' if label in ('reverse','skid-stop','arrest') else policy.event
            if (event=='drive' and ack and not surveyed and (rt,lt,hand)==(1.,0,0)
                    and getattr(getattr(policy,'driver',None),'power_seq',None)==s.seq):
                event='power'
            publish(token,s.seq,event)
        raise ValueError('trip timeout')


def queued(pilot,s):
    """A stopped lead or crossing blocks the car, not the next junction."""
    if pilot.why!='body':
        return False
    here=complex(s.x,s.y)
    f=complex(s.fx,s.fy)
    world=pilot.c.world
    for key,a in world.tracks.items():
        if not 0<=s.t-a.stamp<=.35 or abs(a.height-s.z)>2:
            continue
        q=(a.pos-here)/f
        if -2<q.real<17 and abs(q.imag)<3.1:
            return True
        # An adjacent car can overlap the rear corner of the swept
        # envelope at rest. Banning the next lane cannot clear it. Keep
        # the original route and let the normal sweep decide when to go.
        if (-6.5<q.real<=-2 and 1.5<abs(q.imag)<3.5 and
                key in world.observed and s.t-a.stamp<=.20 and
                not a.pedestrian and (a.heading/f).real>.8):
            return True
    return False


def blocked_exit(net,pilot,s,threats=()):
    """Look through a fork for a stationary lead on a single outbound lane."""
    road,i=pilot.road,pilot.i
    world=pilot.c.world
    if (not world.tracks or not hasattr(road,'junction') or
            not 0<=s.t-world.stamp<=.20 or pilot.retreat or pilot.planner.waiting or
            not 4<=road.junction[i]<=76 or abs(s.fz)>.08):
        return
    fork=i+road.junction[i]
    root=road.ids[i]
    if (road.ids[fork-1]!=root or
            len({k for _,k,_ in net.next.get(root,())
                 if k in net.lanes and net.lanes[k].flags&32})<2):
        return
    leads=[a for key,a in world.tracks.items() if key in world.observed and
           not a.pedestrian and a.stamp==world.stamp and abs(a.velocity)<.45 and
           ((not threats and not a.police) or
            (threats and a.police and a.pursuing and any(a is threat for threat in threats)))]
    if not leads:
        return
    j=fork
    while j<min(road.end,i+91) and road.junction[j]==0:
        j+=1
    if j>=min(i+91,road.end-10):
        return
    lane=road.ids[j]
    for station in range(j,min(i+91,road.end),2):
        if road.ids[station]!=lane:
            break
        p,f,h=road.p[station],road.f[station],road.deck[station]
        here=[a for a in leads if abs(a.pos-p)<1.65 and abs(a.height-h-.42)<1
              # A pursuing unit may park across the exit. For ordinary
              # queues retain the same-direction requirement.
              and (a.police or (a.heading/f).real>.94)]
        if here:
            # Several approach splines can terminate at the same point.
            # When every one feeds only this exit there is still just
            # one corridor beyond the junction. A neighbouring through
            # lane, ambiguous connection or unknown record vetoes this.
            matches={m.lane for m in net.matches(p,h,6.,.65,f)}
            if matches-{lane} and (lane not in matches or any(
                    k not in net.lanes or not net.lanes[k].flags&32 or
                    {dst for _,dst,_ in net.next.get(k,())}!={lane}
                    for k in matches-{lane})):
                # The tail of a queue can overlap a junction seam. Discard
                # those witnesses, but keep checking distinct cars farther
                # along the same exit. A seam alone never proves a blockage.
                leads=[a for a in leads if a not in here]
                if not leads:
                    return
                continue
            return fork,lane


def clearing_split(pilot,s):
    """A fresh moving lead can release a split before a route replacement."""
    if pilot.why!='split':
        return False
    p,f=pilot.road.p[pilot.i],pilot.road.f[pilot.i]
    for key,a in pilot.planner.reservations.items():
        if (key not in pilot.planner.waiting or key not in pilot.c.world.observed
                or not 0<=s.t-a.stamp<=.25 or abs(a.height-s.z)>2):
            continue
        q=(a.pos-p)/f
        v=a.velocity/f
        if 0<q.real<=34 and abs(q.imag)<6 and v.real>2 and abs(v.imag)<1.5:
            return True
    return False


def search_area(net,s,first,kind,lane,local,bike,name,token,sensor):
    def permitted():
        return requested(token) and not Path('cancel').exists() and not Path('alert').exists()
    if sensor is None and not permitted():
        raise ValueError('departure cancelled')
    if kind=='rejoin':
        ports,centres=local
        if not ports:
            return None,[]
        tile=(sensor.survey(s,ports,fine=True) if sensor else
              survey(s,name and name+'.rejoin',permitted,ports,fine=True))
        tile.fine=True
        try:
            steps,_=turnaround(tile,s,ports,bike,limit=700)
        except ValueError:
            return None,[]
        # Keep the swept centreline on this directed road. Flat ground
        # can include plazas or the far side of an opposing carriageway.
        if any(min(abs(q-h) for h in centres)>3.
               for _,_,poses in steps for q,_ in poses):
            return None,[]
        return tile,steps
    ports=[] if kind=='landing' else exits(net,s,lane)
    if lane is not None and kind!='landing':
        ports=[q for q in ports if abs(complex(first.gx,first.gy)-q[0])>19]
        if not ports:
            raise ValueError('turnaround lost lane')
    tile=(sensor.survey(s,ports) if sensor else
          survey(s,name and name+'.'+kind,permitted,ports))
    if kind=='skid':
        # A spin can also finish aligned with a valid exit. Do not force
        # a three-point turn if the next directed leg can start here.
        p,f=complex(s.x,s.y),complex(s.fx,s.fy)
        if (any(abs(q-p)<1 and (g/f).real>.99 for q,g,_ in ports)
                and all(open_pose(tile,p+d*f,f,s.z-.38,bike) for d in (0,1,2,3,4))):
            return tile,None
    if kind=='landing':
        p=complex(s.x,s.y)
        f=complex(s.fx,s.fy)
        if not all(open_pose(tile,p+d*f,f,s.z-.38,bike) for d in (0,1,2,3)):
            raise ValueError('unsupported landing')
        return tile,None
    steps,_=turnaround(tile,s,ports,bike)
    return tile,steps


def load_roads(net):
    global parked_net
    parked_net=net


def on_roads(fn,*args):
    return fn(parked_net,*args)


class ParkedWorker(ProcessPoolExecutor):
    """Stage the network before arming. The child has no controller socket."""
    def __init__(self,net):
        ctx=mp.get_context('fork' if 'fork' in mp.get_all_start_methods() else 'spawn')
        super().__init__(1,mp_context=ctx,initializer=load_roads,initargs=(net,))
        self.net=net

    def submit(self,fn,*args):
        if args and args[0] is self.net:
            return super().submit(on_roads,fn,*args[1:])
        return super().submit(fn,*args)


class Trip:
    def __init__(self,road,profile,log,net,worker,name,entry=None,sensor=None):
        self.sensor=sensor
        self.touring=None
        self.previous=[]
        if entry:
            entry.sensor=sensor
        self.profile=profile
        self.passed=0
        cruise=profile.cruise
        self.net,self.cruise,self.log,self.worker,self.name=net,cruise,log,worker,name
        self.avoid=set()
        self.pending=None
        self.surveying=None
        self.survey_count=0
        self.token=None
        self.turned=False
        self.return_lane=None
        self.entry_retry=False
        self.rejoin=None
        self.rejoin_tried=False
        self.arrest=None
        self.lift=None
        self.landed=False
        self.skid_attempted=False
        self.touchdown=None
        self.failed=set()
        self.rest=None
        self.split_until=0.
        self.queue_until=0.
        self.changes=0
        self.distance=road.end if road else 0
        self.entry=entry
        self.launch=getattr(entry,'short_launch',None)
        self.launch_started=False
        self.driver=self.make_driver(road) if road else None
        self.event='drive'
        self.abort=None
        self.stop=Stop()
        self.last_pose=None
        self.damage=0.
        self.combat_loss=None
        self.stable_loss=0.
        self.scuffs=0.
        self.hill_hold=False
        self.physical_stop=None
        self.completed=False
        self.park_anchor=None
        self.park_wait=None
        self.creeping_since=None
        self.park_interrupted()

    def park_interrupted(self):
        """A hitch breaks the neutral observation, never the brake latch."""
        self.neutral_since=None
        self.park_last=None
        self.park_pending=None

    def park_ack(self,s):
        """Accept only the actual actuator's neutral echo for this sample."""
        if self.park_pending is None or self.park_pending[0]!=s:
            self.park_interrupted()
            return False
        _,final=self.park_pending
        self.park_pending=None
        if self.neutral_since is None:
            self.neutral_since=s.t
        self.park_last=s
        self.completed=final
        return True

    def handoff(self,s,motion,first=None):
        # The Pilot has already checked rest, endpoint, heading and deck.
        # A stopped chassis under the brake is not proof of a safe release.
        # Keep the original 3-D gate, including when CET clears the marker.
        goal=first or s
        pin=(goal.gx,goal.gy,goal.gz)
        here=(s.x,s.y,s.z)
        if self.hill_hold:
            return self.hold_on_slope()
        if self.physical_stop is None and motion[-1]!='arrived':
            # G02 continued creeping under the brake. A lost pin allows
            # no propulsion. Request takeover without crediting a stop.
            if (not any((s.gx,s.gy,s.gz)) and .14<=s.planar<.35 and
                    abs(s.z-goal.gz)<2 and math.hypot(s.x-goal.gx,s.y-goal.gy)<=4):
                if self.creeping_since is None:
                    self.creeping_since=s.t
                elif s.t-self.creeping_since>=.55:
                    return self.hold_on_slope()
            else:
                self.creeping_since=None
            return motion
        if self.physical_stop is None:
            self.physical_stop=s.t
            self.park_anchor=s
        p=self.park_anchor
        if (self.touring is not None or s.air or not parked_at_goal(pin,here,s.planar)
                or math.dist(here,(p.x,p.y,p.z))>.04 or not consistent_heading(s,p)):
            return self.hold_on_slope()
        if motion[-1]!='arrived':
            # Reacquiring the corridor invalidates the Pilot's rest timer.
            # Hold in place while it checks the stop again. Never forward
            # a drive request or carry a neutral interval across this gap.
            self.park_interrupted()
            if self.park_wait is None:
                self.park_wait=s.t
            if any(motion[:3]) or s.t-self.park_wait>=1.2:
                return self.hold_on_slope()
            self.event='parking'
            return 0,0,0,1,'park-rest'
        self.park_wait=None
        last=self.park_last
        if self.park_pending is not None or (last is not None and
                (s.seq<=last.seq or not 0<s.t-last.t<NEUTRAL_AFTER)):
            self.park_interrupted()
        final=self.neutral_since is not None and s.t-self.neutral_since>=.65
        self.event='parking'
        self.park_pending=s,final
        return 0,0,0,0,'arrived' if final else 'check-park'

    def hold_on_slope(self):
        self.park_interrupted()
        self.hill_hold=True
        self.event='slope'
        return 0,0,0,1,'hill-hold'

    def mobile_after_damage(self,s,first):
        """Health is a percentage, not a contact sensor. Require stable motion."""
        old=self.last_pose or first
        self.last_pose=s
        if not (0<s.hp<=100 and 0<old.hp<=100):
            return False
        loss=max(0.,old.hp-s.hp)
        self.damage+=loss
        if self.damage<.01:
            return True
        limit={29:1.,37:1.5}.get(self.cruise,0.)
        if s.hp<=limit:
            return False
        if not loss:
            return self.damage-self.stable_loss-self.scuffs<=limit
        dt=s.t-old.t
        dv=math.hypot(s.vx-old.vx,s.vy-old.vy)
        side=abs(s.vy*s.fx-s.vx*s.fy)
        if (s.air or self.lift is not None or not 0<dt<=.12 or
                not consistent_heading(s,old) or dv>1.5+10*dt or
                abs(s.vz-old.vz)>1.5 or side>max(1.,.22*s.planar)):
            return False
        # Stopping under fire can strand an otherwise mobile car. Only
        # separate small, low-impulse losses with exact combat evidence.
        # Count all damage in the gameplay ledger, including these events.
        if (limit and not self.profile.bike and self.combat_loss and
                s.seq==old.seq+1 and dt<=.065 and dv<.35 and
                abs(s.vz-old.vz)<.25 and side<.45 and
                loss<=2 and self.stable_loss+loss<=6 and s.hp>20
                and self.combat_loss(s,old)):
            self.stable_loss+=loss
            print('low impulse in combat',s.seq,round(loss,4),flush=True)
        elif (limit and not self.profile.bike and s.hp>20 and s.planar>.5
                and s.seq==old.seq+1 and dt<=.065 and loss<=1.
                and dv<.55 and abs(s.vz-old.vz)<.35 and side<.65):
            # Several small losses on consecutive stable samples are
            # distinct from a single impact. Never mask a later impact.
            self.scuffs+=loss
        if self.damage-self.stable_loss-self.scuffs>limit:
            return False
        print('mobile after health loss',s.seq,round(loss,4),round(self.damage,4),flush=True)
        return True

    def wait_for_split(self,pilot,s,closed,threats):
        if closed or threats:
            self.split_until=0.
            return False
        # Preserve the actual stopped timestamp and the original pin.
        # Give a moving reservation time to clear and the planner time
        # to rescan, with a hard upper bound even in continuous traffic.
        if clearing_split(pilot,s):
            self.split_until=min(self.rest+4.2,s.t+1.)
        return s.t<self.split_until

    def make_driver(self,road):
        driver=self.profile.apply(Pilot(road,road.end-int(hasattr(road,"reverse_lane")),self.cruise,self.log))
        driver.c.sensor=self.sensor
        if self.sensor is not None:
            self.sensor.full_send_car=driver.c.full_send_car
        return driver

    def can_survey(self,s):
        """Only a continuing forward drive may signal before the replan."""
        prior=self.last_pose
        return (prior is not None and s.seq==prior.seq+1 and s.hp==prior.hp>0
                and self.driver is not None and not self.driver.retreat
                and not (self.abort or self.arrest or self.pending or self.entry
                         or self.surveying or self.lift or self.hill_hold)
                and self.physical_stop is None and s.speed>4)

    def interrupt(self,s):
        self.park_interrupted()
        if self.physical_stop is not None:
            self.park_wait=s.t
        self.stop=Stop()
        self.rest=None
        self.split_until=self.queue_until=0.
        if self.driver:
            self.driver.invalidate(s)
        if self.entry:
            self.entry.invalidate(s)
        self.interrupted_at=s.seq

    def parked_tick(self,s,first,scan):
        # Once the physical rest gate is latched there is no further
        # driving decision. Rebuilding a steering trajectory here could
        # strand a stationary car after a missed neutral echo (AK04).
        if self.park_wait is not None:
            ready=False
            if self.driver and scan and scan[0]>=self.interrupted_at:
                c=self.driver.c
                c.update(s,self.driver.i,scan)
                ready=(c.ready>=self.interrupted_at and c.last_scan>=self.interrupted_at
                       and c.rows and 0<=s.t-c.world.stamp<=.20)
                if ready and (self.driver.parallel_check or c.full_send_car):
                    from terminal import evidence, stationary_support
                    ready=stationary_support(evidence(c,s,first,self.driver.planner.waiting))
            if not ready or s.t-self.park_wait<.55:
                return self.handoff(s,(0,0,0,1,'park-rest'),first)
        return self.handoff(s,(0,0,0,0,'arrived'),first)

    def tick(self,s,first,scan,elapsed):
        if s.dt>=LEASE_LIMIT:
            raise ValueError('observer expired')
        if (s.dt>=NEUTRAL_AFTER or self.last_pose and s.seq>self.last_pose.seq and
                s.t-self.last_pose.t>=NEUTRAL_AFTER):
            if getattr(self,'interrupted_at',None)!=s.seq:
                self.interrupt(s)
        if self.touring is not None:
            from dataclasses import replace
            first=self.touring
            s=replace(s,gx=first.gx,gy=first.gy,gz=first.gz)
        if (not self.hill_hold and self.physical_stop is None and
                elapsed>min(590,max(136,45+self.distance/8))):
            self.abort='trip time budget'
        prior=self.last_pose
        if not self.mobile_after_damage(s,first):
            self.abort='impact or airborne'
        if s.air or self.lift is not None:
            # Mandatory arrest even for a short suspension unload. A car
            # may only be surveyed again after a continuous low-impulse
            # landing on the original straight and a verified full stop.
            if self.lift is None:
                self.lift=s
                self.arrest='landing'
                self.stop=Stop()
            start=self.lift
            if self.profile.bike:
                unsafe=s.planar>16
            else:
                # Include delay, braking at 6 m/s² and a four-metre buffer.
                span=math.ceil(.2*start.planar+start.planar**2/12)+4
                unsafe=(not prior or s.seq!=prior.seq+1 or not 0<s.t-prior.t<NEUTRAL_AFTER
                    or s.t-start.t>.11 or s.planar>29 or s.hp!=prior.hp
                    or abs(s.fz)>.065 or abs(s.vz)>1.5 or abs(s.z-start.z)>.09
                    or math.hypot(s.vx-prior.vx,s.vy-prior.vy)>.75
                    or abs(s.vy*s.fx-s.vx*s.fy)>.6 or not consistent_heading(s,prior)
                    or not self.driver or self.driver.end-self.driver.i<100
                    or max(map(abs,self.driver.road.k[self.driver.i:self.driver.i+span]))>.004)
            if (unsafe or self.landed or self.entry or self.pending or
                    not self.driver or self.driver.retreat or self.driver.abort or
                    s.t-start.t>.16 or abs(s.vz)>2.5 or abs(s.fz)>.23 or
                    s.speed<0 or not consistent_heading(s,start)):
                self.abort='impact or airborne'
            if not s.air:
                self.lift=None
                self.landed=True
                if not self.profile.bike:
                    self.touchdown=s
        if self.touchdown:
            if (s.hp!=self.touchdown.hp or not consistent_heading(s,self.touchdown)
                    or abs(s.vz)>2.5 or abs(s.vy*s.fx-s.vx*s.fy)>1.2 or s.speed<-.15):
                self.abort='unstable landing'
            if self.pending:
                self.touchdown=None
        try:
            if not self.abort and (self.hill_hold or (
                    self.physical_stop is not None and s.planar>=.05)):
                return self.hold_on_slope()
            if not self.abort and self.physical_stop is not None:
                try:
                    return self.parked_tick(s,first,scan)
                except (ValueError,OSError):
                    # Lost parking evidence cannot authorize neutral.
                    return self.hold_on_slope()
            motion=self(s,first,scan)
            if self.touring is not None and motion[-1]=='arrived' and elapsed<550:
                self.turned=False
                self.touring,lane=tour(self.net,s,self.previous)
                self.previous.append(lane)
                self.driver=None
                self.pending=self.touring,self.worker.submit(select,self.net,self.touring,self.cruise,(),self.profile.bike)
                self.avoid.clear()
                self.failed.clear()
                self.stop=Stop()
                return 0,*self.stop.step(s),'tour'
            if self.abort:
                return motion
            return self.handoff(s,motion,first)
        except Exception as exc:
            if s.planar<.14:
                raise
            self.abort=str(exc)
            return 0,*self.stop.step(s),'guard'

    def inspect(self,s,first,kind):
        local=None
        if kind=='rejoin':
            road,i=self.rejoin
            ports=[(road.p[j],road.f[j],j) for j in range(i+7,i+15)
                   if abs(road.deck[j]+.42-s.z)<.85]
            local=ports,road.p[max(0,i-6):i+17]
        self.survey_count+=1
        name=self.name
        if name and self.survey_count>1:
            name=f'{name}.{self.survey_count}'
        self.surveying=s,self.worker.submit(search_area,self.net,s,first,kind,
            self.return_lane,local,self.profile.bike,name,self.token,self.sensor)
        self.stop=Stop()
        return 0,*self.stop.step(s),'survey'

    def __call__(self,s,first,scan):
        if self.abort:
            pedals=self.stop.step(s)
            if self.stop.settled(s):
                raise ValueError(self.abort)
            return 0,*pedals,'stopping'
        if self.arrest:
            pedals=self.stop.step(s)
            if not self.stop.settled(s) or s.air:
                return 0,*pedals,'arrest'
            kind,self.arrest=self.arrest,None
            if kind=='skid' and (s.hp<60 or abs(s.fz)>.10 or abs(s.vz)>.20 or
                                 not owned(first,s) or identity(s)!=identity(first)):
                raise ValueError('unsafe recovery pose')
            return self.inspect(s,first,kind)
        if self.surveying:
            parked,future=self.surveying
            if (not owned(parked,s) or s.planar>.18 or s.t-parked.t>6.
                    or not consistent_heading(parked,s) or abs(parked.z-s.z)>.15 or
                    math.hypot(s.x-parked.x,s.y-parked.y)>.18):
                raise ValueError('turnaround pose changed')
            if not future.done():
                return 0,*self.stop.step(s),'survey'
            tile,steps=future.result()
            self.surveying=None
            if self.rejoin and not steps:
                # Resume ordinary rerouting from rest with fresh perception.
                return self.resume_road(s,stationary=True)
            if steps is None:
                self.distance-=max(0,self.driver.end-self.driver.i)
                self.driver=None
                self.pending=s,self.worker.submit(select,self.net,s,self.cruise,tuple(self.avoid),self.profile.bike)
                return 0,*self.stop.step(s),'planning'
            self.entry=Departure(tile,s,steps,self.profile.bike)
            self.entry.sensor=self.sensor
            self.driver=None
            self.stop=Stop()
        if self.entry:
            if self.launch and not self.launch_started:
                if not launch_parked(self.launch.origin,s):
                    raise ValueError('departure invalidated')
                self.launch_started=True
            try:
                motion=self.entry.step(s,scan)
            except ValueError as exc:
                if (not self.launch and str(exc)=='departure tracking' and not self.rejoin
                        and not self.entry_retry and s.planar<3.5):
                    self.entry_retry=True
                    self.arrest='recover'
                    self.entry=None
                    self.stop=Stop()
                    return 0,*self.stop.step(s),'arrest'
                self.abort=str(exc)
                return 0,*self.stop.step(s),'entryabort'
            if motion:
                return motion
            if self.launch and not self.launch.landed(s):
                raise ValueError('short launch missed lane')
            self.entry=None
            if self.rejoin:
                return self.resume_road(s)
            self.return_lane=None
            self.pending=s,self.worker.submit(select,self.net,s,self.cruise,(),self.profile.bike)
        pilot=self.driver
        if self.pending:
            origin,future=self.pending
            if (not owned(origin,s) or math.hypot(origin.x-s.x,origin.y-s.y)>.25 or
                    abs(origin.z-s.z)>.15 or not consistent_heading(s,origin) or
                    s.t-origin.t>2 or s.planar>.3):
                self.abort='replacement pose expired'
                return 0,*self.stop.step(s),'reject'
            if not future.done():
                return 0,*self.stop.step(s),'planning'
            self.pending=None
            try:
                road,plan=future.result()
                if self.launch and (not self.launch.landed(s) or not self.launch.accepts(road,plan)):
                    raise ValueError('short launch route changed')
                road.project(complex(s.x,s.y),complex(s.fx,s.fy),0)
            except ValueError as exc:
                if not pilot:
                    raise
                print('no alternate',exc,flush=True)
            else:
                self.launch=None
                # Charge the new leg only once. Otherwise every detour
                # adds the entire abandoned route to the timeout.
                if pilot:
                    self.distance-=max(0,pilot.end-pilot.i)
                self.distance+=road.end
                self.changes+=1
                print('replacement',self.changes,road.end,sorted(self.avoid),flush=True)
                self.driver=self.make_driver(road)
                self.passed=0
                if self.name:
                    self.worker.submit(Path(self.name+f'.swap{self.changes}').write_text,json.dumps(plan))
                self.rest=None
                return 0,*self.stop.step(s),'changed'
        threats=interceptors(pilot.c.world,s)
        pilot.planner.threats=threats
        exit_hold=None
        if (self.changes<3 and not pilot.abort and
                (not threats or self.cruise==37 and not self.profile.bike and self.touring is None)):
            exit_hold=blocked_exit(self.net,pilot,s,threats)
        held=pilot.hold_station
        pilot.hold_station=None
        if exit_hold and exit_hold[1] not in self.failed:
            # Start approach braking on the first sighting. Only reserve
            # the fork if the current brake estimate fits before entry.
            fork=exit_hold[0]
            if held==fork-10 or fork-pilot.i>=stopping(
                    s.planar,0,pilot.planner.lag,pilot.planner.brake,pilot.planner.power)+3:
                pilot.hold_station=fork-10
        cmd=pilot(s,first,scan)
        if (cmd[-1]=='fail-stop' and pilot.abort=='slip' and not self.skid_attempted
                and self.profile.hoon and not self.profile.bike and self.cruise in (29,37)
                and not self.pending and not self.rejoin and not self.return_lane
                and not self.launch and not self.touring and not self.lift and not self.touchdown
                and not threats and not s.air and s.hp>=60 and self.damage-self.scuffs<.01
                and identity(s)==identity(first) and any((s.gx,s.gy,s.gz))
                and pilot.end-pilot.i>=20 and s.planar<=26):
            # The tracker remains failed. Keep its brake until the car
            # settles, then survey a new departure under the same trip.
            # Never re-enter a slide with the old trajectory or steering.
            self.skid_attempted=True
            self.arrest='skid'
            self.stop=pilot.stop
            return 0,0,cmd[2],cmd[3],'skid-stop'
        if cmd[-1]=='reapproach':
            # A measured median, missing observation or out-of-gate stop
            # invalidates the parallel finish. Replan once from rest on
            # the directed network. Never alter the marker or grant credit.
            if (s.planar>=.14 or self.changes>=3 or self.avoid or
                    not getattr(pilot.road,'stop_bound',None)):
                raise ValueError('unverified parallel approach')
            self.avoid.add(pilot.road.ids[-1])
            self.pending=s,self.worker.submit(select,self.net,s,self.cruise,tuple(self.avoid),self.profile.bike)
            return 0,*self.stop.step(s),'planning'
        if cmd[-1]=='done' and hasattr(pilot.road,'reverse_lane'):
            if s.planar>=.14 or self.turned:
                raise ValueError('turnaround not parked or already tried')
            self.turned=True
            self.return_lane=pilot.road.reverse_lane
            return self.inspect(s,first,'turn')
        if (s.planar>.13 or pilot.retreat or getattr(pilot,'rear_wait',None)
                or pilot.abort or cmd[-1]=='arrived'):
            self.rest=None
            self.split_until=0.
            self.queue_until=0.
        elif self.rest is None:
            self.rest=s.t
        elif s.t-self.rest<=2.2:
            # The last reservation can expire on the very tick when a
            # reroute first becomes eligible. Remember its departure.
            self.wait_for_split(pilot,s,None,threats)
            if queued(pilot,s):
                self.queue_until=s.t+1.
        elif self.changes<3 and pilot.end-pilot.i>22:
            # Keep observing a temporary queue. Rerouting from behind
            # the same car reset local reservations and led to successively
            # longer trips without changing the obstruction at all.
            closed=roadblock(self.net,pilot,s,threats)
            if (exit_hold and pilot.hold_station is not None and
                    abs(pilot.i-pilot.hold_station)<=4 and not pilot.pause):
                # Never swap a road while moving. Let a short queue
                # disperse before excluding its lane from the next search.
                if not threats and s.t-self.rest<4:
                    return cmd
                # Require a second observation after parking. A lost
                # actor or a traffic release cancels this detour.
                # A new scan may have released the roadblock. Check current
                # pursuit status and the exact fork again before rerouting.
                fresh=interceptors(pilot.c.world,s)
                if bool(fresh)!=bool(threats) or blocked_exit(self.net,pilot,s,fresh)!=exit_hold:
                    return cmd
                closed=exit_hold[1]
            if self.wait_for_split(pilot,s,closed,threats):
                return cmd
            if not closed:
                # The first clear sweep often precedes wheel movement by
                # several frames. Give the existing command a chance to
                # move the car before treating the wait as a failed lane.
                if queued(pilot,s):
                    self.queue_until=s.t+1.
                if s.t<self.queue_until:
                    return cmd
            if (not self.rejoin_tried and not closed and not threats and
                    pilot.why in ('edge','bend') and not pilot.planner.waiting and
                    abs(s.fz)<.08 and hasattr(pilot.road,'deck')):
                self.rejoin_tried=True
                self.rejoin=pilot.road,pilot.i
                return self.inspect(s,first,'rejoin')
            # Only replace after verified rest. Request a path excluding
            # the next failed lane. A pending route has no output authority.
            root=pilot.road.ids[pilot.i]
            next_id=closed or next((k for k in pilot.road.ids[pilot.i+1:] if k!=root),None)
            if next_id is not None and next_id not in self.failed:
                self.failed.add(next_id)
                # A police closure is temporary. Only this search excludes
                # it. Every leg still routes to the original trip pin.
                if not (closed and threats):
                    self.avoid.add(next_id)
                excluded=tuple(sorted(self.avoid | {next_id}))
                self.pending=s,self.worker.submit(select,self.net,s,self.cruise,excluded,self.profile.bike)
                return 0,*self.stop.step(s),'planning'
        count=len(pilot.planner.passed)
        self.event='drive'
        if count>self.passed:
            self.event='pass'
            self.passed=count
        elif pilot.retreat or (self.rest is not None and s.t-self.rest>1.4):
            self.event='block'
        return cmd

    def resume_road(self,s,stationary=False):
        road,i=self.rejoin
        self.rejoin=None
        j,_=road.project(complex(s.x,s.y),complex(s.fx,s.fy),i if stationary else i+3,radius=5 if stationary else 3)
        if abs(s.z-.42-road.deck[j])>1.2:
            raise ValueError('wrong recovery deck')
        self.driver=self.make_driver(road)
        self.driver.i=self.driver.station=j
        self.passed=0
        self.rest=None
        return 0,*self.stop.step(s),'rejoined'


def shorter_entry(net,s,cruise,tile,ports,onward,steps,lane):
    """One bounded tile retry before committing to a long directed detour."""
    from dataclasses import replace
    distance=onward[lane]
    if distance<=max(1300,2.5*math.hypot(s.x-s.gx,s.y-s.gy)):
        return steps,lane
    origin=complex(s.x,s.y)
    nearby=[port for port in ports if abs(port[0]-origin)<=14
            and onward[port[2]]+650<distance]
    if nearby:
        try:
            alternate,key=turnaround(tile,s,nearby,False)
            p,f=alternate[-1][2][-1]
            projected=replace(s,x=p.real,y=p.imag,fx=f.real,fy=f.imag)
            road,plan=select(net,projected,cruise)
            if (plan['parts'][0][0]==key and not plan.get('access')
                    and not hasattr(road,'reverse_lane') and road.end+650<distance):
                return alternate,key
        except ValueError:
            pass
    return steps,lane


def launch_parked(origin,s):
    return (identity(origin)==identity(s) and origin.seq<=s.seq and 0<=s.t-origin.t<=6
            and not s.air and s.planar<.14 and consistent_heading(origin,s)
            and abs(origin.z-s.z)<.12 and math.hypot(origin.x-s.x,origin.y-s.y)<.12)


@dataclass(frozen=True)
class ShortLaunch:
    origin: State
    target: State
    lane: int
    original: dict
    limit: float
    connector: tuple | None = None

    def landed(self,s):
        return (identity(self.origin)==identity(s) and not s.air and s.planar<.14
                and consistent_heading(self.target,s) and abs(self.target.z-s.z)<.35
                and math.hypot(self.target.x-s.x,self.target.y-s.y)<ENTRY_TOLERANCE)

    def accepts(self,road,plan):
        # A directly selected access survey remains a survey. Never turn
        # an unselected, distant projection into an eligible destination.
        old=self.original
        return (not hasattr(road,'reverse_lane') and road.end<self.limit
                and road.goal==complex(self.origin.gx,self.origin.gy)
                and plan['parts'][0][0]==self.lane and plan['parts'][-1]==old['parts'][-1]
                and (self.connector is None or (len(plan['parts'])>=2
                     and plan['parts'][1]==self.connector))
                and plan['miss']<=old['miss'] and plan['pin']==old['pin']
                and plan.get('access')==old['access'] and not plan.get('stop_bound')
                and not plan.get('kerb_bound'))


def straight_extension(net,source,start,match,parts):
    """A nearby split can supply runout beyond a surveyed lateral move.

    Require a mapped, aligned through connection. The car must still
    settle on the sibling before the split and reselect that same exit.
    """
    lane=net.lanes[match.lane]
    if (len(parts)<2 or source.flags&32 or lane.flags&32 or
            min(source.width,lane.width)<4.5 or not 4<=match.distance<=5.5 or
            min(source.length-start.station,lane.length-match.station)<13 or
            abs(parts[0][2]-lane.length)>.01):
        return False
    key,begin,end=parts[1]
    arm=net.lanes[key]
    if (not arm.flags&32 or arm.flags&(128|512) or lane.id not in arm.incoming
            or begin>.01 or end-begin<8 or arm.width<4.5):
        return False
    p,z,f=lane.at(lane.length)
    for d in range(9):
        q,h,g=arm.at(begin+d)
        if abs(q-p-f*d)>.45 or abs(h-z)>.25 or (g/f).real<.995:
            return False
    return True


def short_launch(net,s,profile,road,plan,capture,parked,current):
    """One measured forward transfer before an unusually long directed trip."""
    p,f=complex(s.x,s.y),complex(s.fx,s.fy)
    split=profile.cruise==37 and not plan.get('access')
    distance=abs(p-road.goal)
    if (profile.bike or profile.cruise<29 or s.planar>=.14
            or road.end<=max(1300,(2. if split else 2.5)*distance) or hasattr(road,'reverse_lane')
            or 'access' not in plan or plan.get('stop_bound') or plan.get('kerb_bound')
            or getattr(s,'air',True) or abs(s.fz)>.06):
        return
    starts=net.matches(p,s.z-.42,10,.35,f)
    if (not starts or starts[0].distance>.85 or starts[0].angle>.1
            or starts[0].lane!=plan['parts'][0][0]):
        return
    source=net.lanes[starts[0].lane]
    if source.group in (None,0,65535) or source.flags&(128|512) or source.width<3:
        return
    terminal,_,stop=plan['parts'][-1]
    goals=[m for m in net.matches(road.goal,s.gz,9,1.65)
           if m.lane==terminal and abs(m.station-stop)<.01]
    if not goals:
        return
    limit=road.end-650-20
    for match in starts[1:4]:
        lane=net.lanes[match.lane]
        if (lane.group!=source.group or lane.flags&(128|512) or lane.width<3 or match.angle>.1
                or match.distance<2.5 or match.station+(13 if split else 18)>lane.length):
            continue
        # A native route can nominate a survey, never a connecting edge.
        candidate=next(net.search(match,goals,getattr(net,'tight',set()),
                                  min(1800,limit),frontier=True),None)
        if not candidate or candidate[3][-1]!=plan['parts'][-1]:
            continue
        connector=None
        if (match.station+18>lane.length or candidate[3][0][2]<match.station+17
                or road.end<=2.5*distance):
            if not split or not straight_extension(net,source,starts[0],match,candidate[3]):
                continue
            connector=candidate[3][1]
        q,z,g=lane.at(match.station+11)
        if abs(q-p)>14 or abs(z+.42-s.z)>.35 or (g/f).real<.99:
            continue
        ports=[(q,g,lane.id)]
        if not parked():
            raise ValueError('departure cancelled')
        try:
            tile=capture(ports)
        except ValueError as exc:
            if str(exc) not in ('incomplete departure area','approach outside survey'):
                raise
            tile=None
        try:
            if tile is None:
                return
            steps,key=turnaround(tile,s,ports,False,limit=700)
            if (key!=lane.id or not 1<=len(steps)<=10 or
                    any(d!=1 or len(poses)!=4 for d,_,poses in steps) or
                    any((axis/f).real<.45 for _,_,poses in steps for _,axis in poses)):
                return
            point,axis=steps[-1][2][-1]
            target=replace(s,x=point.real,y=point.imag,z=tile.height(point)+.42,
                           fx=axis.real,fy=axis.imag)
            if connector is not None:
                end,_,axis=lane.at(lane.length)
                if ((end-point)/axis).real<ENTRY_TOLERANCE+.25:
                    return
            proof=ShortLaunch(s,target,key,plan,limit,connector)
            if not proof.accepts(*select(net,target,profile.cruise)):
                return
        except ValueError:
            return
        finally:
            if not parked():
                raise ValueError('departure cancelled')
            if not launch_parked(s,current()):
                raise ValueError('departure invalidated')
        entry=Departure(tile,s,steps,False)
        entry.short_launch=proof
        return None,dict(entry=[(d,k) for d,k,_ in steps],lane=key,
                         short_launch=True,pin=plan['pin'],access=plan['access']),entry


def prepare(net,first,profile,capture,parked,current,*,shorten=True):
    cruise=profile.cruise
    entry=None
    try:
        road,plan=select(net,first,cruise,bike=profile.bike)
    except ValueError:
        onward={}
        ports=exits(net,first,onward=onward)
        tile=capture(ports)
        brisk=(profile.bike and cruise==37 and
               min(abs(p-complex(first.x,first.y)) for p,_,_ in ports)<=10)
        try:
            steps,lane=turnaround(tile,first,ports,profile.bike,brisk=brisk)
        except ValueError:
            if not brisk:
                raise
            brisk=False
            steps,lane=turnaround(tile,first,ports,profile.bike)
        if not profile.bike:
            steps,lane=shorter_entry(net,first,cruise,tile,ports,onward,steps,lane)
        if not parked():
            raise ValueError('departure invalidated')
        entry=Departure(tile,current(),steps,profile.bike,brisk=brisk)
        road=None
        plan=dict(entry=[(d,k) for d,k,_ in steps],lane=lane)

    if road and shorten:
        alternate=short_launch(net,first,profile,road,plan,capture,parked,current)
        if alternate:
            return alternate
    return road,plan,entry


def execute(net,req,name):
    token,epoch,seq,car,speed,bike,slide,cinematic=req[:8]
    rolling=token.endswith("-roll")
    first=frame()
    if os.environ.get('SILVERHAND_PHYSICS') not in (None,'street' if first.assist==6 else 'standard'):
        raise ValueError("missing configured physics")
    if (first.assist==6)!=token.removesuffix("-roll").endswith("-street"):
        raise ValueError("unexpected physics owner")
    require_destination(req,(first.gx,first.gy,first.gz))
    if ((first.epoch,first.car)!=(epoch,car) or not 0<=first.seq-int(seq)<12
            or (not rolling and first.planar>.25)):
        raise ValueError('park before requesting a ride')
    if rolling and not rolling_pose(first.vx,first.vy,first.fx,first.fy,first.air,first.dt):
        raise MovingStart('not moving forward')
    if '-practice-' in token:
        # Separate parked test only. A real marker can never be discarded.
        from course import Course,Line
        lab=os.environ.get('SILVERHAND_PRACTICE')
        prefix,kind=token.removesuffix('-street').rsplit('-practice-',1)
        if not lab or bike!='0' or rolling or not kind or not prefix:
            return 'fail'
        line=Line.read(Path(lab)/'line.json')
        if not requested(token):return 'hand'
        parked=frame()
        if not owned(first,parked) or first.assist!=parked.assist:return 'hand'
        require_destination(req,(parked.gx,parked.gy,parked.gz))
        if REQUEST.read_text().split()!=req:return 'hand'
        return drive(token,parked,Course(kind,parked,line=line),name)
    touring=None
    if not any((first.gx,first.gy,first.gz)):
        try:
            touring,_=tour(net,first)
        except ValueError as exc:
            if rolling:
                raise MovingStart(str(exc)) from exc
            raise
    profile=Profile.parse(speed,bike,slide,cinematic)
    def parked():
        current=frame()
        return (requested(token) and not Path('cancel').exists() and not Path('alert').exists()
                and owned(first,current) and current.planar<.2 and
                math.hypot(first.x-current.x,first.y-current.y)<.25)
    if rolling:
        # No stationary tiles, reverse launch or off-road manoeuvre in motion.
        try:
            road,plan=select(net,touring or first,profile.cruise,bike=profile.bike)
        except ValueError as exc:
            if not touring and not net.matches(complex(first.gx,first.gy),first.gz,9,1.65):
                raise UnsupportedPin('no street at pin height') from exc
            raise MovingStart(str(exc)) from exc
        entry=None
    else:
        road,plan,entry=prepare(net,touring or first,profile,lambda ports:survey(first,name,parked,ports),
                                parked,frame,shorten=touring is None)
    if road:
        print(name,token,road.end,plan['miss'],flush=True)
    if entry:
        print(name,token,"surveyed",plan["lane"],flush=True)
    if name:
        Path(name+'.route').write_text(json.dumps(plan))
    if not requested(token):
        return 'hand'
    with ParkedWorker(net) as worker, capture_file(name,'.road',True) as log:
        policy=Trip(road,profile,log if name else None,net,worker,name,entry)
        policy.touring=touring
        policy.token=token
        policy.combat_loss=combat_loss
        # Executors start lazily. Never fork after opening the actuator.
        worker.submit(os.getpid).result(timeout=3)
        if REQUEST.read_text().split()!=req:
            return 'hand'
        current=frame()
        require_destination(req,(current.gx,current.gy,current.gz))
        if rolling:
            if not observe_start(req,first,policy.driver) or REQUEST.read_text().split()!=req:
                return 'hand'
        elif not owned(first,current) or current.planar>.25:
            raise ValueError('stale trip before arm')
        return drive(token,first,policy,name)


def nearby_approach(net,s,p):
    """Suggest a new map click, never move the accepted destination.

    Limit the parked search to same-level, inbound, trackable approaches
    from the current lane. A graph match cannot establish live clearance.
    """
    heading=complex(s.fx,s.fy)
    if not .85<=abs(heading)<=1.05:
        return
    starts=net.matches(complex(s.x,s.y),s.z-.42,3.,1.25,heading)
    if not starts:
        return
    goals=[]
    for m in net.matches(p,s.gz,60,.85):
        lane=net.lanes[m.lane]
        if (lane.flags&(32|128|512) or not 8<=m.station<=lane.length-8
                or lane.width<4.5 or m.distance<=6):
            continue
        goals.append(m)
    if not goals:
        return
    # Test at most two projections. A blocked turn or disconnected
    # destination must not be presented as a nearby approach.
    for m in goals[:2]:
        q,z,f=net.lanes[m.lane].at(m.station)
        candidate=replace(s,gx=q.real,gy=q.imag,gz=z)
        from routes import alternatives
        result=next(alternatives(net,candidate,22,budget=2200,retry=False),None)
        if not result or result[1]['parts'][-1][0]!=m.lane or result[1]['miss']>.05:
            continue
        delta=q-p
        direction=('E','NE','N','NW','W','SW','S','SE')[round(math.atan2(
            delta.imag,delta.real)*4/math.pi)%8]
        return 'near'+direction+str(round(abs(delta)))


def pin_hint(net,s):
    """Informational only. A near miss may still admit a verified kerb stop."""
    if not any((s.gx,s.gy,s.gz)) or s.planar>.14:
        return
    p=complex(s.gx,s.gy)
    roads=net.matches(p,s.gz,24,80)
    # A survey can still find a useful stopping place. Warn before
    # activation if even 2 m lateral tracking plus 4 m arrival radius
    # cannot span the distance from any native approach on this deck.
    level=[m.distance for m in roads if abs(m.dz)<=1.65]
    if level and min(level)<=9:
        if min(level)>6:
            return 'offset'
        # A map pin can snap exactly to the common start of several
        # outbound-only splines. Those records provide no inbound path.
        # Never veto a local departure or a nearby parallel approach.
        close=[m for m in roads if abs(m.dz)<=1.65 and m.distance<=9]
        if (abs(p-complex(s.x,s.y))>56 and
                all(m.station<.25 and not net.prev.get(m.lane)
                    and not net.lanes[m.lane].incoming for m in close)):
            return 'outbound'
        # The shortest nominal chain can itself require an infeasible
        # hairpin. Report that while parked, without changing the pin or
        # overriding descent, directional-access or swept support checks.
        direct=abs(p-complex(s.x,s.y))
        if 150<direct<1200 and getattr(net,'tight',None):
            starts=net.matches(complex(s.x,s.y),s.z-.42,4,1.25,complex(s.fx,s.fy))
            strict=[m for m in close if m.distance<=3.55]
            if len(starts)==1 and strict:
                paths=list(net.search(starts[0],strict,(),4200,frontier=True))
                if paths and all(cost>max(2500,3*direct) and any(
                        key in net.tight for key,_,_ in parts) for _,_,cost,parts in paths):
                    return 'detour'
        return
    nearest=min(roads,key=lambda m:m.distance,default=None)
    if nearest and nearest.distance<=4 and abs(nearest.dz)>1.65:
        return 'above' if nearest.dz<0 else 'below'
    suggestion=nearby_approach(net,s,p)
    if suggestion:
        return suggestion
    if nearest and nearest.dz<-4:
        return 'above'
    if nearest and nearest.dz>4:
        return 'below'
    return 'away'


def advise(net,previous):
    """An optional parked preview cannot change requests or issue controls."""
    try:
        a=read_frame(False)
        if not a:
            return previous
        s=state(a)
        if s.planar>.14:
            return None
        key=identity(s)
        if previous==key:
            return previous
        hint=pin_hint(net,s)
        if hint:
            path=FRAME.with_name('pinhint')
            tmp=path.with_suffix('.new')
            tmp.write_text(' '.join([a[0],a[1],a[2],*a[21:24],hint,a[0]])+'\n')
            tmp.replace(path)
        return key
    except (OSError,ValueError):
        return previous


def serve():
    net=Network.load(os.environ.get('SILVERHAND_LANES','lanes.json'))
    if not net.lanes:
        raise ValueError('empty lane graph')
    net.add_changes()
    print('additional merges',link_merges(net),flush=True)
    last=previous=None
    next_preview=0.
    print('ready',flush=True)
    while not Path('cancel').exists() and not Path('alert').exists():
        time.sleep(.015)
        if not REQUEST.exists():
            continue
        req=REQUEST.read_text().split()
        if len(req)!=TRIP_FIELDS or req[0]!=req[-1] or last==req[0]:
            if req==['OFF'] and time.monotonic()>=next_preview:
                previous=advise(net,previous)
                next_preview=time.monotonic()+.25
            continue
        last=req[0]
        name='logs/'+str(time.time_ns()) if Path('recording').is_file() else None
        if os.getenv('SILVERHAND_EVIDENCE'):
            name=str(Path(os.environ['SILVERHAND_EVIDENCE'])/str(time.time_ns()))
        try:
            result=execute(net,req,name)
        except MovingStart as exc:
            result='align'
            print(str(exc),flush=True)
        except UnsupportedPin:
            result='offroad'
            print('no nearby goal on destination level',flush=True)
        except Disconnected as exc:
            result='disconnected'
            print(str(exc),flush=True)
        except (BrokenPipeError,ConnectionResetError):
            result='hand'
            print('lease released',flush=True)
        except Exception:
            result='fail'
            traceback.print_exc()
        print(last,result,flush=True)
        if requested(last):
            try:
                publish(last,frame().seq,result)
            except (OSError,ValueError):
                pass


if __name__=='__main__':
    serve()
