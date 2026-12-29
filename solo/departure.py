"""Low-speed entry search on a measured stationary tile. No graph snapping."""
from cmath import exp, phase
import heapq
from math import hypot
from time import monotonic, sleep, time_ns

from drive import FRAME, Stop
from path import clamp
from surface import Surface
from traffic import World

ENTRY_TOLERANCE=1.28


def bounds(s,ports,*,fine=False):
    origin=complex(s.x,s.y)
    if fine:
        return origin-16-16j,65,65,.5
    q=min((p for p,_,_ in ports),key=lambda p:abs(p-origin),default=origin)
    if abs(q-origin)<15:
        return origin-19.2-19.2j,49,49,.8
    # Include the off-network approach, exit and turn envelope while
    # staying within the observer's ray budget and request radius.
    margin=16.
    step=.8
    # Keep the stopped pose on a grid sample and keep the ray cost
    # bounded for diagonal approaches.
    if (abs(q.real-s.x)+32)*(abs(q.imag-s.y)+32)>3400:
        step=.95
    a=origin+step*complex(round((min(q.real-s.x,0)-margin)/step),
                          round((min(q.imag-s.y,0)-margin)/step))
    extent=origin-q
    return a,1+int((abs(extent.real)+2*margin)/step),1+int((abs(extent.imag)+2*margin)/step),step


def survey(s,name,valid,ports=(),*,fine=False):
    a,n,m,h=bounds(s,ports,fine=fine)
    if n*m>5600 or abs(a-complex(s.x,s.y))>79:
        raise ValueError('approach outside survey')
    job=f'{time_ns()} {s.epoch} {a.real} {a.imag} {s.z} {n} {m} {h}'
    FRAME.with_name('survey').write_text(job+'\n')
    end=monotonic()+4.7
    result=FRAME.with_name('surface')
    while monotonic()<end:
        sleep(.055)
        if not valid():
            raise ValueError('departure cancelled')
        if result.exists():
            rows=result.read_text().splitlines()
            if len(rows)==n*m+2 and rows[0]==rows[-1]==job:
                if name:
                    with open(name+'.surface','x') as f:
                        f.write('\n'.join(rows)+'\n')
                tile=Surface(rows)
                tile.clear=tile.distances(tile.blocked)
                return tile
    raise ValueError('incomplete departure area')


class UnsupportedPin(ValueError):
    """No nearby street at the marker elevation."""


class Disconnected(ValueError):
    """A street is present, but we lack a supported connection."""


def exits(net,s,required=None,*,onward=None):
    from routes import KERB_APPROACH, SPUR_APPROACH, paired_stop, terminal_candidate
    here=complex(s.x,s.y)
    pin=complex(s.gx,s.gy)
    goals=net.matches(pin,s.gz,9,1.65)
    if not any(m.distance<=7.5 for m in goals):
        raise UnsupportedPin("no nearby goal on destination level")
    access=not any(m.distance<=3.55 for m in goals)
    if required is not None and access:
        raise Disconnected("turnaround requires a direct destination lane")
    ports=[]
    matches=net.matches(here,s.z-.42,14,1.3)
    reach=14
    if not matches:
        reach=56
        matches=net.matches(here,s.z-.42,reach,1.3)
    direct=[]
    paired=[]
    for m in matches[:8]:
        if required is not None and m.lane!=required:
            continue
        # A return on the selected opposite lane is a short, directed
        # connection. Don't expand an 11 km tree while holding the brake.
        budgets=(120,) if required is not None else (1800,11000)
        for budget in budgets:
            for d,dz,_,parts in net.search(m,goals,getattr(net,"tight",set()),budget,frontier=True):
                if terminal_candidate(net,parts,pin,d,access):
                    direct.append((m,parts))
                    break
                # Only the outer search can establish that no direct lane
                # was available. Require an independent shared edge or spur,
                # never a presumed connection to the other half of the road.
                if (not direct and not access and required is None and budget==budgets[-1]
                        and paired_stop(net,parts,pin,goals,(),d,dz)):
                    paired.append((m,parts))
                    break
            else:
                continue
            break
    # Preserve existing survey choices and turnaround restrictions. A
    # fallback opens only a survey; the tile and live stop still need proof.
    for m,route in direct or paired:
        lane=net.lanes[m.lane]
        runway=SPUR_APPROACH if not direct and lane.access_only else KERB_APPROACH
        if onward is not None:
            # Compare only existing directed paths, including the distance
            # beyond the measured tile. This is not clearance to enter.
            onward[lane.id]=sum(b-a for _,a,b in route)
        for j in range(-10,13,2):
            k=m.station+j
            # An entry ahead of the match may consume the runway or
            # pass the first required turn. Include the entry tolerance.
            if ((access or not direct) and
                    k+ENTRY_TOLERANCE+(runway if len(route)==1 else 0)>route[0][2]):
                continue
            if 0<=k<lane.length-4:
                p,h,f=lane.at(k)
                if abs(p-here)<reach and abs(h+.42-s.z)<1.5:
                    ports.append((p,f,lane.id))
    if not ports:
        raise Disconnected('no routable lane in departure area')
    return ports


def arc(p,f,d,k):
    ang=exp(1j*d*k)
    # A turn pivots behind the centre reported by the observer. Model
    # the centre displacement on both sides of a gear change.
    arm=1.0 if d>0 else .7
    return p+f*((ang-1)*(1/(1j*k)+arm) if k else d),f*ang


def supported_wheels(tile,p,f,z):
    # A step flags the HIGH sample of a pair. If the motorcycle is
    # parked on that surface its tyre track can be fully supported.
    # Check both sides along the swept bike, keeping posts and holes hard.
    last=None
    for x in (-1.1,-.55,0,.55,1.1):
        q=p+x*f
        k=tile.index(q)
        if k<0 or len(tile.cells[k])<3:
            return False
        h,nx,ny=tile.cells[k][:3]
        if abs(h-z)>.95 or (last is not None and abs(h-last)>.14):
            return False
        last=h
        for r in (q,q+.51j*f,q-.51j*f):
            j=tile.index(r)
            if (j<0 or len(tile.cells[j])!=3 or abs(tile.cells[j][0]-h)>.12 or
                    j in tile.blocked and j not in tile.steps):
                return False
    return all(abs(((q-p)/f).real)>1.4 or abs(((q-p)/f).imag)>.75 for q in tile.posts)


def shallow_channel(tile,k):
    """A normal discontinuity on a narrow dip can mark its high lip as a step.

    Only for a slow car rejoining from a fine stationary survey. Check every
    edge responsible for this cell. The measured floor must rise again on
    the other side. A low neighbour or steep normal alone proves nothing.
    """
    if (not getattr(tile,'fine',False) or k not in tile.steps or tile.h>.5
            or min(k%tile.n,tile.n-1-k%tile.n,k//tile.n,tile.m-1-k//tile.n)<2):
        return False
    a=tile.cells[k]
    if len(a)!=3 or hypot(*a[1:])>.12:
        return False
    found=False
    for axis,stride in ((1,1),(2,tile.n)):
        for sign in (-1,1):
            j=k+stride*sign
            b=tile.cells[j]
            if len(b)!=3:
                return False
            dz=a[0]-b[0]
            if dz<0 or abs(dz-sign*tile.h*(a[axis]+b[axis])*.5)<=.115:
                continue
            far=tile.cells[j+stride*sign]
            if (not .035<=dz<=.105 or hypot(*b[1:])>.45 or
                    len(far)!=3 or hypot(*far[1:])>.45 or abs(far[0]-a[0])>.045
                    or far[0]-b[0]<.035):
                return False
            found=True
    return found


def body_grid(tile,p,f,z):
    # A coarse disc can veto a long, narrow car parallel to a kerb.
    # Check the full inflated box against every overlapping cell of
    # a fine survey. Include half the grid square on each local axis.
    if tile.h>.5 or abs(f)<.99:
        return False
    f/=abs(f)
    padding=tile.h*.5*(abs(f.real)+abs(f.imag))
    half,wide=2.73+padding,1.26+padding
    for x in (-2.73,2.73):
        for y in (-1.26,1.26):
            if tile.index(p+f*complex(x,y))<0:
                return False
    if not hasattr(tile,'edges'):
        tile.edges={}
        posts={tile.index(point) for point in tile.posts}
        for k in sorted(tile.blocked):
            if k not in posts and shallow_channel(tile,k):
                continue
            q=tile.point(k)
            tile.edges.setdefault((q.real//4,q.imag//4),[]).append(q)
    x,y=p.real//4,p.imag//4
    for a in (x-1,x,x+1):
        for b in (y-1,y,y+1):
            for q in tile.edges.get((a,b),()):
                r=(q-p)/f
                if abs(r.real)<=half and abs(r.imag)<=wide:
                    return False
    for x in (-2.65,-1.3,0,1.3,2.65):
        for y in (-1.2,0,1.2):
            if abs(tile.height(p+f*complex(x,y))-z)>.95:
                return False
    return True


def open_pose(tile,p,f,z,bike,*,tracking=False):
    reach,width=(.94,1.18) if bike else (1.8,2.05)
    for q in (p-reach*f,p,p+reach*f):
        if tile.room(q)<width or abs(tile.height(q)-z)>.95:
            if not bike and getattr(tile,'fine',False):
                return body_grid(tile,p,f,z)
            return bike and (tracking or bool(getattr(tile,"steps",()))) and supported_wheels(tile,p,f,z)
    return True


def plan(tile,s,ports,bike,limit=1800,*,brisk=False):
    origin=complex(s.x,s.y)
    forward=exp(1j*phase(complex(s.fx,s.fy)))
    kmax=.21 if bike and brisk else .20 if bike else .178
    z=s.z-.38
    if not open_pose(tile,origin,forward,z,bike):
        raise ValueError('unsupported initial footprint')
    # Bounded hybrid search. Stop before every direction change. Each edge
    # retains its actual pose, direction, curvature and swept samples.
    far=min(abs(p-origin) for p,_,_ in ports)>14
    if far:
        # Use a ground-connected distance field so a building cannot
        # attract every local arc towards a blocked straight line.
        tile.offset=[0.]*len(tile.cells)
        goal,axis,_=min(ports,key=lambda item:abs(item[0]-origin))
        field=tile.approach(goal,1.18 if bike else 2.05)
        limit=4200
    queue=[(0,0,0,origin,forward,0,0,[])]
    visited={}
    serial=0
    while queue and len(visited)<limit:
        _,cost,_,p,f,direction,changes,steps=heapq.heappop(queue)
        key=(round(p.real),round(p.imag),round(phase(f)*6),direction,changes)
        if cost>=visited.get(key,1e9):
            continue
        visited[key]=cost
        for q,g,lane in ports:
            if (steps and direction==1 and abs(q-p)<ENTRY_TOLERANCE and abs(phase(g/f))<.19
                    and all(open_pose(tile,p+f*d,f,z,bike) for d in (1,2,3,4))):
                return steps,lane
        if len(steps)>=(44 if far else 14):
            continue
        for sign in (1,-1):
            turns=changes+int(direction not in (0,sign))
            if turns>2 or sign<0 and sum(a<0 for a,*_ in steps)>=3:
                continue
            for k in (0,kmax,-kmax,kmax*.55,-kmax*.55):
                poses=[arc(p,f,sign*i*.5,k) for i in range(1,5)]
                if not all(open_pose(tile,q,g,z,bike) for q,g in poses):
                    continue
                q,g=poses[-1]
                score=cost+(2 if sign>0 else 3)+4*(turns-changes)+abs(k)
                if far and abs(q-goal)>12:
                    estimate=field[tile.index(q)]
                    if estimate==float('inf'):
                        continue
                    score+=.45*max(0,3-tile.room(q))
                else:
                    estimate=min(abs(q-b)+abs(phase(g/h))/kmax for b,h,_ in ports)
                serial+=1
                heapq.heappush(queue,(score+1.45*estimate,score,serial,q,g,sign,turns,
                                      steps+[(sign,k,poses)]))
    raise ValueError('no supported turnaround')


def clear_flank(a,p,f,poses,pad):
    """Require the whole parked box to stay to one side of the car.

    Use the lattice car widths and oriented actor length. In the moving
    ego frame bound each actor corner between samples, not just at nodes.
    For heading change u and centre travel d the chord error is bounded
    by (u² * corner range + 2*u*d)/8, plus u*d/8 for centre arc sag.
    """
    # A rear quarter can overlap both lateral projections. Instead
    # require a fixed separating plane for both circumscribed discs
    # over the entire path. At the permitted chord and yaw limits a
    # circular arc bows at most .95/2*tan(.20/4) < .024 m.
    away=p-a.pos
    radius=hypot(2.73,1.26)+hypot(2.75,1.16)+pad+.025
    if (away/f).real>0 and abs(away)>radius:
        normal=away/abs(away)
        b,h=p,f
        for q,g,_ in poses:
            if (abs(q-b)>.95 or abs(phase(g/h))>.20 or
                    ((q-a.pos)/normal).real<=radius):
                break
            b,h=q,g
        else:
            return True
    h=a.heading/abs(a.heading)
    side=1 if ((a.pos-p)/f).imag>0 else -1
    def gap(q,g):
        axis=h/g
        return (side*((a.pos-q)/g).imag-1.15-1.16*abs(axis.real)
                -2.75*abs(axis.imag)-pad)
    last=gap(p,f)
    if last<=0:
        return False
    for q,g,_ in poses:
        d,u=abs(q-p),abs(phase(g/f))
        if d>.95 or u>.20:
            return False
        margin=gap(q,g)
        reach=max(abs(a.pos-p),abs(a.pos-q))+3.
        # At fraction t from the smaller gap we gain t*|difference|
        # against an error bounded by t*(1-t)*curvature.
        curvature=u*(u*reach+3.02*d)
        if min(last,margin)<=max(0,curvature-abs(last-margin))/4:
            return False
        p,f,last=q,g,margin
    return True


class Departure:
    def __init__(self,tile,s,steps,bike,*,brisk=False):
        self.brisk=brisk and bike
        self.tile,self.bike=tile,bike
        self.world=World()
        self.sensor=None
        self.legs=[]
        p=complex(s.x,s.y)
        f=exp(1j*phase(complex(s.fx,s.fy)))
        for sign,k,poses in steps:
            if not self.legs or self.legs[-1][0]!=sign:
                self.legs.append((sign,[(p,f,k)]))
            self.legs[-1][1].extend((q,g,k) for q,g in poses)
            p,f=poses[-1]
        self.index=0
        self.stop=Stop()
        self.settling=False
        self.interrupted=False
        self.z=s.z-.38
        self.begin=s.t
        self.budget=max(26.,10+sum(len(c) for _,c in self.legs)*.34)
        self.resume=None
        self.flank=None

    def can_creep(self,s,scan,key,p,f,curve,desired):
        w=self.world
        a=w.tracks[key]
        age=s.t-a.stamp
        # Admit a single stopped civilian only after settling, on a fine
        # forward rejoin. Re-prove clearance on every command. In between
        # observations reserve displacement from rest at 6 m/s².
        if not (not self.bike and getattr(self.tile,'fine',False)
                and len(self.legs)==1 and s.planar<=1.05 and abs(desired)<=.235
                and (self.flank==key or self.interrupted and self.stop.settled(s) and age<=.02)
                and not (a.police or a.pedestrian or a.pursuing or a.velocity)
                and a.still_s>=2.2 and abs(a.turn_rate)<.005 and 0<=a.error<=.02
                and .99<=abs(a.heading)<=1.01 and key in w.observed
                and w.seq==scan[0] and a.stamp==w.stamp and 0<=age<=.15):
            return False
        pad=.04+a.error+3*age**2
        if not clear_flank(a,p,f,curve[self.index+1:],pad):
            return False
        # Check measured stopping travel with steering lag and with the
        # requested curvature, including static support in both cases.
        for k in (0,desired):
            poses=[(*arc(p,f,d,k),k) for d in (.5,1.)]
            if (not clear_flank(a,p,f,poses,pad) or
                    not all(open_pose(self.tile,q,g,self.z,False,tracking=True)
                            for q,g,_ in poses)):
                return False
        return True

    def invalidate(self,s):
        # The surveyed tile and directed gear legs are a spatial reference.
        # Discard the local sweep, actor extrapolations and all stop timing.
        self.stop=Stop()
        self.world=World()
        self.resume=s

    def step(self,s,scan):
        if not self.legs:
            return
        if self.resume:
            if s.t-self.resume.t>1.2:
                raise ValueError('departure tracking')
            if scan[0]<self.resume.seq or s.seq<=self.resume.seq:
                return 0,*self.stop.step(s),'entry-sense'
        p=complex(s.x,s.y)
        f=exp(1j*phase(complex(s.fx,s.fy)))
        sign,curve=self.legs[0]
        self.index=min(range(self.index,min(len(curve),self.index+5)),key=lambda j:abs(p-curve[j][0]))
        q,g,k=curve[self.index]
        angle=phase(f/g)
        if (abs(p-q)>1.7 or abs(angle)>.56 or s.t-self.begin>self.budget or
                not open_pose(self.tile,p,f,self.z,self.bike,tracking=True)):
            raise ValueError('departure tracking')
        self.world.refresh(s,self.sensor.world if self.sensor else None)
        if self.resume:
            if self.world.seq<self.resume.seq or not 0<=s.t-self.world.stamp<.20:
                return 0,*self.stop.step(s),'entry-sense'
            # Newly project the stopping sweep from the measured pose.
            # A changed heading or lost support requires a stationary survey.
            for i in range(1,8):
                a,b=arc(p,f,sign*i*.5,k)
                if not open_pose(self.tile,a,b,self.z,self.bike,tracking=True):
                    raise ValueError('departure tracking')
                if self.index+i>=len(curve)-1:
                    break
            self.resume=None
            self.stop=Stop()
        close=[key for key,a in self.world.tracks.items() if abs(a.height-s.z)<2 and
               min(abs(a.pos+dt*a.velocity-p) for dt in (0,.5,1))<6.7]
        near=min(scan[1:10]+scan[22:-3] if sign>0 else scan[-3:])<5.6
        if near and self.bike and sign>0:
            # Side beams can see past a gear change and across a turn.
            # Retain full clearance for actors. For stationary returns
            # check the swept rider and a speed-dependent stopping buffer.
            near=min(scan[1:10:3]+scan[2:10:3])<5.6
            reserve=max(3.15,2.05+.32*s.planar+s.planar**2/6)
            for y,d in zip((-1,0,1),scan[3:10:3]):
                if d<5.6:
                    hit=self.world.origin+self.world.forward*complex(d,y)
                    if d<reserve or any(abs(((hit-a)/b).real)<1.68 and
                                         abs(((hit-a)/b).imag)<.96
                                         for a,b,_ in curve[self.index:self.index+15]):
                        near=True
        # Preserve steering through the braking part of each arc. A zero
        # command during the stop previously unwound the turn before the
        # following reverse segment even began.
        remaining=(len(curve)-1-self.index)*.5-sign*((p-q)/g).real
        desired=curve[min(self.index+2,len(curve)-1)][2]-.32*angle*sign-.105*((p-q)/g).imag
        if self.bike:
            # Walking the bike backwards has nearly twice the steering
            # response of a forward arc. Keep each in the measured range.
            slope=(1.46 if self.brisk else 1.35) if sign>0 else .80
            fraction=min(.78 if sign>0 else .61,.40+slope*abs(desired))
        else:
            fraction=clamp(.36+.64*(abs(desired)/.235)**.55,0,1)
        steer=-fraction*(1 if desired>0 else -1) if abs(desired)>.005 else 0
        if remaining<=.025+s.planar*.065+s.planar**2/7.2:
            self.settling=True
        # A missing observation cannot release an occupied flank, even
        # after World expires the track or a frame hitch clears its cache.
        if (self.flank is not None and self.flank in self.world.observed
                and self.flank not in close and 0<=s.t-self.world.stamp<=.15):
            self.flank=None
        creep=(sign>0 and not near and len(close)==1
               and self.flank in (None,close[0])
               and self.can_creep(s,scan,close[0],p,f,curve,desired))
        if creep:
            self.flank=close[0]
        blocked=near or (not creep and (bool(close) or self.flank is not None))
        self.interrupted |= blocked
        if self.interrupted or self.settling:
            cmd=self.stop.step(s)
            # A swinging ray can lose a rail before the bike stops.
            # Require settled rest even if the next scan looks clear.
            if self.stop.settled(s) or (self.brisk and len(self.legs)>1 and self.settling
                    and not self.interrupted and self.stop.held is not None and s.t-self.stop.held>=.30):
                if self.settling or (len(self.legs)>1 and remaining<.75 and abs(angle)<.19):
                    self.legs.pop(0)
                    self.index=0
                    self.settling=False
                elif blocked:
                    return 0,*cmd,'entrybrake'
                self.interrupted=False
                self.stop=Stop()
            return steer if s.planar>.15 and (self.settling or remaining<2.) else 0,*cmd,'entrybrake'
        self.stop=Stop()
        forward=.35 if creep else 3.25 if self.brisk else 2.7
        power=clamp(.19+.3*((forward if sign>0 else 1.65)-s.planar),0,.24 if creep else .55)
        return steer,power if sign>0 else 0,power if sign<0 else 0,0,'entry'
