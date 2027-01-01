"""Virtual counterpart of the CET observer. Metres, left positive.

The controller receives the same request/response rows and timestamped
actor observations as in the game. No access to the scoring oracle.
"""
from dataclasses import dataclass, field, replace
from math import ceil, floor, inf, isfinite, sqrt
from surface import Surface
from corridor import INFILL, curtain_grade


@dataclass
class Body:
    key: int
    p: complex
    f: complex
    z: float
    speed: float=0
    kind: int=0  # car, police, pedestrian, solid
    half: float=2.35
    wide: float=.99
    release: float=0
    path: object=None
    station: float=0
    velocity: complex=0j
    track: object=None
    visible: bool=True
    # Explicit synthetic loose props only. Never infer mobility from size.
    prop_mass: float | None=field(default=None,kw_only=True)

    @property
    def light_prop(self):
        return (self.kind==3 and type(self.prop_mass) in (float,int) and 1<=self.prop_mass<=20
                and 0<self.half<=.4 and 0<self.wide<=.4 and self.track is None
                and not self.speed and self.path is None and not self.release)

    def advance(self,t,dt):
        if self.kind==3 and self.light_prop and self.velocity:
            # A displaced prop remains a solid obstacle after sliding to rest.
            v=abs(self.velocity)
            duration=min(dt,v/3.)
            self.p+=self.velocity*duration*(1-1.5*duration/v)
            self.velocity*=max(0.,1-3*dt/v)
            return
        self.velocity=0j
        if self.track is not None:
            pose=self.track.sample(t)
            self.visible=pose is not None
            if self.visible:
                self.p,self.z,self.f,self.velocity=pose
            return
        if t<self.release or not self.speed:
            return
        if self.path:
            self.station=min(self.path.length,self.station+dt*self.speed)
            self.p,h,self.f=self.path.at(self.station)
            self.z=h+.42
            if self.station==self.path.length:
                return
        else:
            self.p+=self.f*self.speed*dt
        self.velocity=self.f*self.speed


def overlap(p,f,half,wide,b):
    # Separating axes of two oriented boxes. Independent of plan scoring.
    d=b.p-p
    if abs(d)>half+wide+b.half+b.wide:
        return False
    r=d/f
    q=d/b.f
    rotation=b.f/f
    c,s=abs(rotation.real),abs(rotation.imag)
    return (abs(r.real)<half+c*b.half+s*b.wide and
            abs(r.imag)<wide+s*b.half+c*b.wide and
            abs(q.real)<b.half+c*half+s*wide and
            abs(q.imag)<b.wide+s*half+c*wide)


def contact_motion(s,b,half,wide,point=None):
    """Planar centre velocities at detected contact. No assumed damage law.

    Project onto the shallowest box overlap axis. The result approximates
    normal approach speed, without wheel, deformation or spin velocities.
    A corner tie or coincident centres can leave the normal ambiguous.
    """
    v=complex(s.vx,s.vy)-b.velocity
    motion=dict(relative_mps=abs(v),other_mps=abs(b.velocity),normal_mps=None)
    hit=_axis(s,b,half,wide,point)
    if hit is not None:
        motion['normal_mps']=max(0.,(v/hit[0]).real)
    return motion


def _axis(s,b,half,wide,point=None):
    """Unique minimum separation direction, from ego toward the other box."""
    delta=b.p-(complex(s.x,s.y) if point is None else point)
    f=complex(s.fx,s.fy)
    if abs(f)<.7 or abs(b.f)<.7:
        return None
    f,g=f/abs(f),b.f/abs(b.f)
    def projection(axis,heading,length,width):
        d=heading/axis
        return length*abs(d.real)+width*abs(d.imag)
    axes=[]
    for axis in (f,1j*f,g,1j*g):
        d=(delta/axis).real
        depth=projection(axis,f,half,wide)+projection(axis,g,b.half,b.wide)-abs(d)
        axes.append((depth,d,axis))
    depth,d,axis=min(axes,key=lambda x:x[0])
    if depth<-.001 or abs(d)<1e-6 or any(
            x-depth<.001 and abs((y/axis).imag)>.01 for x,_,y in axes):
        return None
    return (axis if d>0 else -axis),depth


def glance(prev,s,old,b,half,wide):
    """Propose a small inelastic correction, without mutating either body.

    Other cars travel on prescribed rails and receive no impulse. A light
    synthetic prop shares the impulse by mass. Restitution and tangential
    friction are conservative approximations, not measured damage physics.
    """
    p=complex(s.x,s.y)
    f=complex(s.fx,s.fy)
    v=complex(s.vx,s.vy)
    dt=s.t-prev.t
    hit=_axis(s,b,half,wide)
    if (not hit or not b.visible or not old.visible or b.track is not None or s.air or prev.air
            or not .005<=dt<=.055 or not .999<=abs(f)<=1.001
            or not .999<=abs(b.f)<=1.001 or not .25<=s.speed
            or not abs(s.z-b.z)<.5 or not abs(s.fz)<.04 or not s.mass>0):
        return
    axis,depth=hit
    rel=v-b.velocity
    normal=(rel/axis).real
    # Reject spawns, initial interpenetration, swept-only hits, and large
    # angular motion where centroid speed understates contact-point speed.
    prior=complex(prev.x,prev.y)
    pf=complex(prev.fx,prev.fy)
    angular=(half+wide)*abs(f-pf)+(b.half+b.wide)*abs(b.f-old.f)
    closing=((p-prior-b.p+old.p)/axis).real/dt
    if (not 0<depth<=.06 or not .05<normal<=1.5 or not abs(rel)<=8
            or not .05<closing<=1.5 or not max(closing,normal)+angular/dt<=1.5
            or not abs(b.p-old.p-dt*b.velocity)<=.01 or not .999<=abs(pf)<=1.001
            or overlap(prior,pf,half,wide,old)):
        return
    if b.kind==0:
        # Substantial side overlap and shared direction. No nose, rear,
        # glancing corner, oncoming or perpendicular impact exemption.
        if (not (b.f/f).real>.98 or not abs((axis/f).real)<.15
                or abs((rel/axis).imag)<normal or (b.velocity/b.f).real<0
                or not abs((axis/b.f).real)<.15
                or not abs(((b.p-p)/f).real)<half+b.half-.65):
            return
        share=1.
    elif b.light_prop and not b.velocity:
        share=b.prop_mass/(s.mass+b.prop_mass)
    else:
        return
    tangent=(rel/axis).imag
    impulse=axis*complex(1.2*normal,max(-.3*normal,min(.3*normal,tangent)))
    shift=axis*(depth+.008)
    velocity=v-share*impulse
    position=p-share*shift
    other=replace(b,p=b.p+(1-share)*shift,velocity=b.velocity+(1-share)*impulse)
    if (not abs(velocity)<abs(v) or not (velocity/f).real>.1
            or not abs((velocity/f).imag)<.2*(velocity/f).real
            or overlap(position,f,half,wide,other)):
        return
    return replace(s,x=position.real,y=position.imag,vx=velocity.real,
                   vy=velocity.imag,vz=s.vz*abs(velocity)/abs(v)),other


def beam(p,d,b):
    a=(p-b.p)/b.f
    v=d/b.f
    lo,hi=0.,1.
    for x,u,r in ((a.real,v.real,b.half),(a.imag,v.imag,b.wide)):
        if abs(u)<1e-8:
            if abs(x)>r:
                return inf
        else:
            x1,x2=(-r-x)/u,(r-x)/u
            lo=max(lo,min(x1,x2))
            hi=min(hi,max(x1,x2))
            if hi<lo:
                return inf
    return lo


class PostField:
    """Offline geometry from positive horizontal survey hits only.

    A return is a point on a face sampled 65 cm above local ground. Its
    extent is unknown. Use a small disc for finite coverage, never joining
    returns across gaps. The height band and radius are approximations.
    """
    radius=.12
    height_band=.50
    pitch=16

    def __init__(self, surveys):
        self.grid={}
        for survey in surveys:
            for row in survey.cells:
                if len(row)!=5 or row[0]<-900:
                    continue
                ground,_,_,x,y=row
                if not all(map(isfinite,(x,y,ground))):
                    raise ValueError('invalid post return')
                index=floor(x/self.pitch),floor(y/self.pitch)
                self.grid.setdefault(index,[]).append((complex(x,y),ground+.65))

    def nearby(self,a,b,r):
        x0=floor((min(a.real,b.real)-r)/self.pitch)
        x1=floor((max(a.real,b.real)+r)/self.pitch)
        y0=floor((min(a.imag,b.imag)-r)/self.pitch)
        y1=floor((max(a.imag,b.imag)+r)/self.pitch)
        for x in range(x0,x1+1):
            for y in range(y0,y1+1):
                yield from self.grid.get((x,y),())

    def blocks_chord(self,a,b,za,zb):
        """The same sampled static discs as scan(), on a graded chord."""
        d=b-a
        for point,height in self.nearby(a,b,self.radius):
            t=max(0.,min(1.,((point-a)/d).real)) if d else 0.
            if (abs(point-a-t*d)<=self.radius and
                    abs(height-za-t*(zb-za))<=self.height_band):
                return True
        return False

    def scan(self,s,depths):
        """Only Static channels and the three combined rear ranges change."""
        p,f=complex(s.x,s.y),complex(s.fx,s.fy)
        scale=abs(f)
        r=self.radius/scale
        far=len(depths) in (35,36)
        aim=depths[32] if len(depths)==36 else 0.
        long=far and depths[30]>2e9
        reach=280 if long else 160
        count=15 if long else 9
        spread=abs(aim)*reach
        for point,height in self.nearby(p-14*f,p+(reach if far else 58)*f,6+self.radius+spread):
            local=(point-p)/f
            if abs(local.imag)>6+r+spread:
                continue
            if far and 58-r<=local.real<=reach+r:
                # Nearest of the parallel Static extension beams.
                across=local.imag-local.real*aim
                side=.2*max(-count,min(count,round(across/.2)))
                norm=1+aim*aim
                h=r*r*norm-(across-side)**2
                if h>=0:
                    center=local.real+(across-side)*aim/norm
                    dx=sqrt(h)/norm
                    hit=max(58.,center-dx)
                    if (center+dx>=58 and hit<=reach and
                            abs(s.z+.68+hit*s.fz-height)<=self.height_band):
                        depths[31]=min(depths[31],hit)
            if 2.85-r<=local.real<=58+r:
                for i,y in enumerate((-1,0,1,-3,3,-6,6,*INFILL)):
                    origin=max(-1,min(1,y))
                    slope=(y-origin)/55.15
                    # Nearest intersection of a slanted beam with the disc.
                    offset=local.imag-origin-(local.real-2.85)*slope
                    norm=1+slope*slope
                    h=r*r*norm-offset*offset
                    if h<0:
                        continue
                    center=local.real+offset*slope/norm
                    dx=sqrt(h)/norm
                    if center+dx<2.85 or center-dx>58:
                        continue
                    hit=max(2.85,center-dx)
                    if abs(s.z+.68+hit*s.fz-height)<=self.height_band:
                        j=3+3*i if i<7 else 22+i-7
                        depths[j]=min(depths[j],hit*scale*scale)
            elif -14-r<=local.real<=-2.9+r:
                for i,y in enumerate((-1,0,1)):
                    h=r*r-(local.imag-y)**2
                    if h<0:
                        continue
                    dx=sqrt(h)
                    if -local.real+dx<2.9 or -local.real-dx>14:
                        continue
                    hit=max(2.9,-local.real-dx)
                    if abs(s.z+.65-hit*s.fz-height)<=self.height_band:
                        depths[i-3]=min(depths[i-3],hit*scale*scale)

    def contact(self,before,after,half,wide):
        """Sample the relative footprint even during a long render frame."""
        a,b=complex(before.x,before.y),complex(after.x,after.y)
        u,v=complex(before.fx,before.fy),complex(after.fx,after.fy)
        reach=abs(complex(half,wide))+self.radius
        n=max(1,ceil((abs(b-a)+reach*abs(v-u))/.22))
        for point,height in self.nearby(a,b,reach):
            if abs(point-b)>reach+abs(b-a):
                continue
            for j in range(n+1):
                t=j/n
                z=before.z+t*(after.z-before.z)
                if abs(height-z)>.95:
                    continue
                f=u+t*(v-u)
                if abs(f)<.1:
                    continue
                q=(point-a-t*(b-a))*abs(f)/f
                if max(0,abs(q.real)-half)**2+max(0,abs(q.imag)-wide)**2<self.radius**2:
                    return True
        return False


class CombinedPosts:
    """Independent measured fields. Neither surveys nor other hits are replaced."""
    def __init__(self,fields):
        self.fields=tuple(fields)

    def scan(self,s,depths):
        for field in self.fields:
            field.scan(s,depths)

    def contact(self,*args):
        return any(field.contact(*args) for field in self.fields)

    def blocks_chord(self,*args):
        return any(not hasattr(field,'blocks_chord') or field.blocks_chord(*args)
                   for field in self.fields)


class Sensor:
    def __init__(self,scene,bodies,fault=''):
        self.scene=scene
        self.bodies=bodies
        self.static=[b for b in bodies if b.kind==3]
        # Keep measured geometry out of the actor list, generated surveys
        # and traffic behaviour. Never access command or scan logs here.
        surveys=getattr(scene,'surveys',())
        self.posts=PostField(surveys) if surveys else None
        fields=getattr(scene,'static_fields',())
        if fields:
            self.posts=CombinedPosts((*fields,self.posts) if self.posts else fields)
        self.token=1
        self.world=self.road=''
        self.pending=self.batch=None
        self.sprint=None
        self.arc_line=None
        self.scan=None
        self.fault=fault
        self.seen_misses=set()

    def request(self,values):
        if values[2]<0 and len(values) in (79,109) and values[-1]==values[2]:
            self.batch=None
        self.pending=values

    def sections(self,s,p):
        if self.batch is None and self.pending:
            v,self.pending=self.pending,None
            if s.seq-v[1]>6:
                return
            self.fast=v[2]<0
            self.short_survey=len(v)==79 and getattr(self,"full_send_car",False)
            if self.fast:
                if len(v) not in (79,109) or v[2]!=v[-1] or str(v[0])!=str(s.epoch) or s.seq<v[1]:
                    return
                v=[*v]
                v[2]=v[-1]=-v[2]
            self.extended=len(v)>84
            self.long=len(v)>104
            if self.extended and (len(v)>149 or len(v)%5!=4 or str(v[0])!=str(s.epoch)
                                  or v[-1]!=v[2] or s.seq<v[1]):
                return
            self.sprint=(s.seq,s.epoch,v[2]) if self.extended else None
            if self.arc_line and self.arc_line[1]!=v[2]:
                self.arc_line=None
            self.arc_batch=(s.epoch,v[2],s.t,[])
            self.batch=iter(zip(*[iter(v[3:-1])]*5))
            self.left=(len(v)-4)//5
            self.rows=v[:3]
            self.height=s.z-.42
            self.dist=0.
        if self.batch is None:
            return
        tick=getattr(self,"traffic_tick",s.seq%4==1)
        if self.fast:
            count=7 if self.long else 5
        elif self.long:
            count=3 if tick else 8
        elif self.short_survey:
            count=2 if tick else 4
        else:
            count=4 if self.extended else 3
        for _ in range(min(count,self.left)):
            tag,x,y,fx,fy=next(self.batch)
            q,f=complex(x,y),complex(fx,fy)
            dist=abs(q-p)
            if self.extended and (not dist<(280 if self.long else 160) or abs(abs(f)**2-1)>=.01 or
                                  s.epoch!=self.sprint[1] or s.seq-self.rows[1]>12):
                self.batch=None
                self.sprint=None
                return
            step=min(14,max(2,dist-self.dist))
            self.dist=dist
            self.rows.extend((tag,s.t))
            height=self.height
            cells=self.scene.strip(q,f,height)
            observations=getattr(self.scene,'observations',None)
            if getattr(observations,'dropouts',None):
                for k in observations.first_miss(q,f,height,self.seen_misses):
                    cells[k]=(-999.,0.)
            for j,(z,slope) in enumerate(cells):
                if abs(z-height)>1.4+.26*step:
                    z,slope=-999,0
                else:
                    if j==4:
                        self.height=z
                    if self.static:
                        at=q+1.6j*(j-4)*f
                        for b in self.static:
                            if abs(b.z-z)<2 and beam(at-step*f,(step+1)*f,b)<=1:
                                z=-997
                                break
                self.rows.extend((z,slope))
            if self.long and 0<=tag<22000:
                # Only the final measured cells, including dropouts and
                # static vetoes. Interleaved, terminal and rear rows do not
                # belong to the chain (observer.lua row[11], [15], [17]).
                self.arc_batch[3].append((tag,q,f,self.rows[-10],self.rows[-6],self.rows[-4]))
            self.left-=1
        if not self.left:
            self.arc_line=self.arc_batch
            self.rows.extend((s.seq,self.rows[2]))
            self.road=' '.join(map(str,self.rows))
            self.batch=None
            return self.fast and self.long

    def opposite(self,s,p,f):
        """Last clear left station on completed observed road chords."""
        if not self.arc_line:
            return
        epoch,token,stamp,line=self.arc_line
        if (not self.sprint or not self.long or epoch!=s.epoch or
                self.sprint[1:]!=(epoch,token) or not 0<=s.t-stamp<=.4
                or not 0<=s.seq-self.sprint[0]<=5 or len(line)<14):
            return
        first,q,g,*_=line[0]
        if abs(q-p)>10 or (f*g.conjugate()).real<.9:
            return
        last=first
        for a,b in zip(line,line[1:]):
            i,u,h,z,left,outer=a
            j,v,k,w,right,edge=b
            span=abs(v-u)
            if not (all(isfinite(x) and x>=-900 for x in (z,left,outer,w,right,edge))
                    and 0<j-i<=14 and 1<=span<=15 and abs(left-right)<=.30*span
                    and (abs(left-right)<=.25*span or
                         (abs((left-right)-(z-w))<=.08 and
                          abs((left-right)-(outer-edge))<=.08))
                    and abs(outer-left)<=.2 and abs(edge-right)<=.2
                    and abs(right-w)<=.34 and (h*k.conjugate()).real>=.94):
                break
            if self.blocked_arc(u,v,h,k,left,right,span):
                break
            last=j
        if last-first>=90:
            return f'R{token}:{last}'

    def blocked_arc(self,u,v,h,k,z0,z1,span):
        chords=[(u+y*1j*h,v+y*1j*k) for y in (2.55,3.65,4.75)]
        if self.posts and any(self.posts.blocks_chord(a,b,z0+.78,z1+.78)
                              for a,b in chords):
            return True
        for actor in self.bodies:
            if not actor.visible or abs(actor.p-u)>span+5+actor.half+actor.wide:
                continue
            # Clip each ray to the actor's vertical band before the
            # oriented box test. Use the same deck tolerance as scan.
            delta=actor.z-.42-z0
            lo,hi=0.,1.
            if z1!=z0:
                a,b=sorted(((delta-2)/(z1-z0),(delta+2)/(z1-z0)))
                lo,hi=max(0.,a),min(1.,b)
                if lo>hi:
                    continue
            elif abs(delta)>2:
                continue
            for start,end in chords:
                d=end-start
                if beam(start+lo*d,(hi-lo)*d,actor)<=1:
                    return True
        return False

    def observe(self,s):
        p,f=complex(s.x,s.y),complex(s.fx,s.fy)
        tick=s.seq%4==1
        # The game emits sequence 1 as its first scan. Some fixtures
        # prime the observer with a synthetic frame zero.
        if self.scan and self.scan[0]>0 and getattr(self,'full_send_car',False):
            frames=s.seq-int(self.scan[0])
            if self.sprint and self.long:
                tick=frames>=4 or (s.planar>=18 and frames>=3 and s.t-self.scan_time>=.110)
            else:
                tick=tick or frames>=4
            if s.planar<3:
                tick=frames>=4 or (frames>=3 and s.t-self.scan_time>=.15)
        self.traffic_tick=tick
        refreshed=self.sections(s,p)
        if self.scan and ((not tick and not refreshed) or self.fault=='stale' and 3<s.t<3.18):
            return self.scan
        self.scan_time=s.t
        rows=[s.seq,s.t,s.x,s.y,s.z,s.fx,s.fy,s.fz]
        for d in (9,23,38):
            for y in (-5,-2.5,0,2.5,5):
                h=self.scene.ground(p+f*complex(d,y),s.z-.42+d*s.fz)
                rows.append(h if min(s.z,s.z+d*s.fz)-4<=h<=s.z+d*s.fz+4 else -999)
        gap=[1,1]
        survey=getattr(self,'passing_survey',False)
        if survey and abs(s.fz)<.02:
            gap=[2,2]
        nearby=[]
        extension=[]
        far=(self.sprint and self.sprint[1]==s.epoch and 0<=s.seq-self.sprint[0]<=5)
        long=far and self.long
        aim=0.
        if long and getattr(self,'full_send_car',False) and self.arc_line:
            epoch,token,stamp,line=self.arc_line
            if self.sprint[1:]==(epoch,token) and 0<=s.t-stamp<=.4:
                near=None
                for _,point,axis,z,*_ in line:
                    along=((point-p)*f.conjugate()).real
                    if 0<=along<=14 and z>-900 and near is None:
                        near=point
                    if 100<=along<=150 and z>-900:
                        d=(axis if near is None else point-near)*f.conjugate()
                        if d.real>.98 and abs(d.imag)<=.025*d.real:
                            aim=d.imag/d.real
                        break
        ray=f*complex(1,aim)
        distance=280 if long else 160
        # Optional camera dropout at a junction. Only the first vehicle
        # on each physical cross ray can restore a lost outer track.
        cross=set()
        if self.fault=='flank':
            vehicles=[b for b in self.bodies if b.visible and b.kind in (0,1)
                      and abs(b.z-s.z)<2 and abs(b.p-p)<36]
            for sign in (-1,1):
                for d in (2,4,6,8,10,12,15,18,21,24,27,30):
                    origin=p+f*complex(d,1.55*sign)
                    depth,key=min(((beam(origin,18.45j*sign*f,b),b.key) for b in vehicles),
                                  default=(inf,None))
                    if depth<=1:
                        cross.add(key)
        for b in self.bodies:
            if not b.visible:
                continue
            local=(b.p-p)/f
            if (survey and -4<local.real<205 and abs(local.imag)<10 and
                    abs(b.z-s.z-s.fz*local.real)<2):
                for k,sign in enumerate((-1,1)):
                    if gap[k]==2 and any(beam(p+f*complex(1,y*sign),199*f,b)<=1
                                         for y in (2.6,3.65,4.7)):
                        gap[k]=1
            if abs(local)>(285 if long else 170 if far else 90):
                continue
            if far and abs(b.z-s.z-s.fz*local.real)<2:
                reach=b.half+b.wide
                if 58-reach<=local.real<=distance+reach and abs(local.imag-aim*local.real)<=(3. if long else 1.8)+reach*(1+abs(aim)):
                    extension.append(b)
            if abs(b.z-s.z)<2:
                nearby.append(b)
                # Match observer.lua's six longitudinal Vehicle rays per
                # side. Both ray heights meet a modelled car on this deck.
                if b.kind in (0,1) and -21<local.real<17 and abs(local.imag)<11:
                    for k,sign in enumerate((-1,1)):
                        if gap[k] and local.imag*sign>-2:
                            for j in range(6):
                                if beam(p+f*complex(-16,sign*(1.55+j)),28*f,b)<=1:
                                    gap[k]=0
                                    break
            if b.kind==3 or self.fault=='lost' and 2.2<s.t<3.0:
                continue
            if (self.fault in ('flank','flank-before') and b.kind in (0,1)
                    and abs(local.imag)>6.55+b.wide and b.key not in cross):
                continue
            kind=3 if b.kind==1 and self.fault=='pursuit' else b.kind
            if survey and kind==0 and b.half==2.35 and b.wide==.99:
                kind=4
            rows.extend((b.key,b.p.real,b.p.imag,b.z,b.velocity.real,b.velocity.imag,
                         0,b.f.real,b.f.imag,kind))
        if (survey and long and gap[1] and
                any(rows[i+9] in (0,4) and 2<(q:=(complex(rows[i+1],rows[i+2])-p)/f).real<94
                    and abs(q.imag)<14 for i in range(23,len(rows),10))):
            gap[1]=self.opposite(s,p,f) or gap[1]
        self.world=' '.join(map(str,rows+['gap',*gap]))
        scan=[s.seq]
        for y in (-1,0,1,-3,3,-6,6):
            a=complex(2.85,max(-1,min(1,y)))
            d=complex(58,y)-a
            depth=[100.,100.,100.]
            for b in nearby:
                k=max(0,b.kind-1)
                depth[k]=min(depth[k],a.real+d.real*beam(p+f*a,d*f,b))
            scan.extend(depth)
        for y in INFILL:
            origin=p+f*complex(2.85,y)
            scan.append(min([100.]+[2.85+55.15*beam(origin,55.15*f,b) for b in nearby if b.kind==3]))
        if far:
            depth=300. if long else 200.
            for b in extension:
                step,count=(.2,15 if long else 9) if b.kind==3 else (.75,4 if long else 2)
                for i in range(-count,count+1):
                    depth=min(depth,58+(distance-58)*beam(p+58*ray+f*complex(0,i*step),(distance-58)*ray,b))
            scan.extend(((2000000000 if long else 1000000000)+self.sprint[2],depth))
            if aim:
                scan.append(aim)
        for y in (-1,0,1):
            origin=p+f*complex(-2.9,y)
            scan.append(min([100.]+[2.9+11.1*beam(origin,-11.1*f,b) for b in nearby]))
        if self.posts is not None:
            self.posts.scan(s,scan)
        if (long and survey and scan[31]>88 and
                all(d==100 for d in (*scan[1:10],*scan[22:30]))):
            grade=curtain_grade(rows[8:23],s.z,s.fz)
            if grade is not None:
                scan[30]+=.5 if grade==0 else .25
                # Keep every prior hit. A second sweep at the measured
                # deck slope can shorten range, never hide an actor.
                for b in self.bodies:
                    if not b.visible:
                        continue
                    local=(b.p-p)/f
                    reach=b.half+b.wide
                    if (not 2.85-reach<=local.real<=distance+reach or
                            abs(local.imag-aim*local.real)>3.+reach*(1+abs(aim)) or abs(b.z-s.z-grade*local.real)>=2):
                        continue
                    step,count=(.2,15) if b.kind==3 else (.75,4)
                    for i in range(-count,count+1):
                        hit=beam(p+2.85*ray+f*complex(0,i*step),(distance-2.85)*ray,b)
                        scan[31]=min(scan[31],max(58.,2.85+(distance-2.85)*hit))
                if self.posts is not None:
                    extra=scan.copy()
                    self.posts.scan(replace(s,fz=grade),extra)
                    scan[31]=min(scan[31],extra[31])
                    if min(*extra[1:10],*extra[22:30])<100:
                        scan[31]=58.
        self.scan=scan
        return scan

    def survey(self,s,ports=(),*,fine=False):
        from departure import bounds
        origin,n,m,step=bounds(s,ports,fine=fine)
        job=f'1 {s.epoch} {origin.real} {origin.imag} {s.z} {n} {m} {step}'
        for original in self.scene.surveys:
            if (not self.static and (n,m)==(original.n,original.m)
                    and abs(original.o-origin)<step*.25 and abs(original.h-step)<1e-6):
                from copy import copy
                # Preserve normals and individual post returns. Rounding a
                # second time can close an observed exit through the kerbs.
                tile=copy(original)
                tile.clear=tile.distances(tile.blocked)
                return tile
        rows=[job]
        for y in range(m):
            for x in range(n):
                q=origin+step*complex(x,y)
                h=self.scene.ground(q,s.z-.42)
                if h<-900 or any(abs(h-b.z)<2 and overlap(q,1,.4,.4,b) for b in self.static):
                    rows.append('-999')
                else:
                    rows.append(f'{h} 0 0')
        tile=Surface(rows+[job])
        tile.clear=tile.distances(tile.blocked)
        return tile
