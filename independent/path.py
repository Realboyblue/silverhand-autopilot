"""Convert native Ink polylines to a frozen metric reference."""
from cmath import phase
from math import exp, sqrt, sin, cos, ceil, pi


def clamp(x, lo, hi):
    return min(hi,max(lo,x))


def trim_backtrack(points,heading):
    # The minimap may start at the previous lane node even when the
    # straight segment from there passes back through our front axle.
    # Only remove a short, collinear retrace, never a real turnaround.
    if not heading:
        raise ValueError("missing heading")
    origin=points[0]
    previous=0j
    for j,z in enumerate(points[1:12],1):
        local=(z-origin)/heading
        if abs(local.imag)>.5 or local.real< -10:
            break
        if local.real>0:
            if previous.real< -1 and abs(phase(local-previous))<.10:
                return [origin]+points[j:]
            break
        if local.real<previous.real:
            previous=local
    return points


def decode(raw, s, quest=False):
    a = list(map(float,raw.split()))
    origin = complex(*a[1:3])
    pin = complex(*a[4:6])
    cam = complex(*a[7:9])
    if not 0<=s.seq-a[0]<=12 or abs(origin-complex(s.x,s.y))>.3 or abs(pin-complex(s.gx,s.gy))>.1:
        raise ValueError("old GPS")
    def vertices(j):
        n=int(a[j])
        if not 0<=n<=12000 or j+2*n>=len(a):
            raise ValueError("incomplete GPS")
        return [complex(a[i],-a[i+1]) for i in range(j+1,j+2*n,2)]
    guide=vertices(9)
    if len(guide)<3 or abs(guide[-1]-guide[0])<1 or abs(pin-origin)<25:
        raise ValueError("no baseline")
    scale=(pin-origin)/(guide[-1]-guide[0])
    if not .2<abs(scale)<2 or abs(cam)<.1 or abs(phase(1j*scale/cam))>.095:
        raise ValueError("camera mismatch")
    # Only choose the quest on an explicit lab request. Leave both map targets untouched.
    line=vertices(10+2*len(guide)) if quest else guide
    if len(line)<3:
        raise ValueError("missing line")
    points=[origin+scale*(v-line[0]) for v in line]
    # Trim the sideways snap to the lane, only if the continuation is ahead.
    heading=complex(s.fx,s.fy)
    corrected=trim_backtrack(points,heading)
    if corrected is not points:
        return corrected
    if abs(points[1]-origin)<5:
        for j,z in enumerate(points[2:],2):
            delta=(z-origin)/heading
            if abs(delta)>=8:
                if delta.real>5 and abs(delta.imag)<.45*delta.real:
                    points=[origin]+points[j:]
                break
    return align_start(points,heading)


def align_start(points,heading):
    """Ease an initial map snap into a forward lane, never through a U-turn."""
    if abs(heading)<.8 or len(points)<3:
        return points
    origin=points[0]
    f=heading/abs(heading)
    # At a junction a pin can start with a right-angle lane snap.
    # Turn at bounded curvature from the actual pose, then blend laterally
    # over a sustained outgoing tangent. The road sampler still has to
    # verify the whole proposed turn and the outside of the vehicle.
    for j,q in enumerate(points[1:],1):
        if abs(q-origin)<11:
            continue
        d=(q-origin)/f
        ahead=next((x for x in points[j+1:] if abs(x-q)>38),None)
        if ahead is None or abs(d)>22:
            break
        g=(ahead-q)/abs(ahead-q)
        turn=phase(g/f)
        if not .72<abs(turn)<1.86 or abs(phase((q-origin)/g))>.28:
            break
        radius=10.
        sign=1 if turn>0 else -1
        n=ceil(radius*abs(turn))
        arc=[origin+radius*f*complex(sin(k*abs(turn)/n),sign*(1-cos(k*turn/n)))
             for k in range(n+1)]
        dest=(ahead-arc[-1])/g
        if abs(dest.imag)>12 or dest.real<32:
            break
        length=min(44,dest.real)
        blend=[arc[-1]+g*complex(length*t,dest.imag*t**3*(10-15*t+6*t*t))
               for t in (k/24 for k in range(1,25))]
        # Do not shortcut an intervening curve, fold or stop.
        tail=points[j+1:]
        m=tail.index(ahead)
        if any(abs(((x-q)/g).imag)>1 or ((x-q)/g).real<-.5 for x in tail[:m]):
            break
        return arc+blend+tail[m:]
    # Require a forward, nearly straight continuation observed beyond the snap.
    for j,q in enumerate(points[1:],1):
        d=(q-origin)/f
        if d.real<-.5 or abs(d.imag)>6+.28*d.real:
            return points
        if d.real<24:
            continue
        if d.real>55 or abs(d.imag)>.4*d.real:
            return points
        following=next((z for z in points[j+1:] if abs(z-q)>6),None)
        if following is None:
            return points
        u=(following-q)/f
        if u.real<=0 or abs(u.imag)>.38*u.real:
            return points
        slope=u.imag/u.real
        if abs(d.imag-d.real*slope)>7:
            return points
        return [origin+f*complex(t*d.real,t*t*((3-2*t)*d.imag+(t-1)*d.real*slope))
                for t in (k/16 for k in range(16))]+points[j:]
    return points


def lane_connectors(raw):
    """Bridge short lateral map edges between aligned parallel stretches."""
    i=20
    while i+34<len(raw):
        u=raw[i]-raw[i-16]
        if abs(u)<15.9 or abs(phase((raw[i+2]-raw[i])/u))<.88:
            i+=1
            continue
        f=u/abs(u)
        for j in range(i+3,min(i+15,len(raw)-20)):
            gap=(raw[j]-raw[i])/f
            after=(raw[j+16]-raw[j])/f
            if abs(gap.imag)<2 or abs(gap.real)>3 or after.real<15.9 or abs(after.imag)>1.7:
                continue
            start=raw[i-20]
            d=(raw[j+20]-start)/f
            if not 36<d.real<44 or abs(d.imag)>12:
                continue
            # Resample in metres to avoid retaining phantom progress
            # from the transverse part of the map polyline.
            n=round(d.real)
            raw[i-20:j+20]=[start+f*complex(t*d.real,d.imag*t**3*(10+t*(6*t-15)))
                             for t in (k/n for k in range(n))]
            i+=n
            break
        i+=1



def round_hairpins(raw):
    """Fit a bounded U-turn between long, nearly antiparallel legs.

    The arc is a frame for terrain checks. It cannot authorise steering
    without a connected corridor. Leave ambiguous folds for the veto.
    """
    j=49
    while j+49<len(raw):
        if abs(raw[j+6]-raw[j-6])>9:
            j+=1
            continue
        a,b=raw[j-48],raw[j+48]
        u=raw[j-15]-a
        v=raw[j+15]-b
        if min(abs(u),abs(v))<32 or abs(phase(u/v))>.36:
            j+=1
            continue
        axis=(u/abs(u)+v/abs(v))
        axis/=abs(axis)
        separation=(b-a)/axis
        if not 2.5<=abs(separation.imag)<=20 or abs(separation.real)>12:
            j+=1
            continue
        side=1 if separation.imag>0 else -1
        radius=11.
        peak=max(((q-a)/axis).real for q in raw[j-10:j+11])
        center=a+axis*complex(peak-radius,separation.imag/2)
        arc=[center+radius*axis*complex(sin(k*pi/36),-side*cos(k*pi/36))
             for k in range(37)]
        def join(p,q,f,g):
            d=abs(q-p)
            return [p+(q-p)*t*t*(3-2*t)+d*t*(1-t)*((1-t)*f-t*g)
                    for t in (k/40 for k in range(40))]
        dense=(join(a,arc[0],u/abs(u),axis)+arc[:-1]+
               join(arc[-1],b,-axis,-v/abs(v))+[b])
        points=[a]
        total=0.
        for p,q in zip(dense,dense[1:]):
            d=abs(q-p)
            while d>0 and len(points)<=total+d:
                points.append(p+(q-p)*((len(points)-total)/d))
            total+=d
        if abs(points[-1]-b)<.5:
            points.pop()
        raw[j-48:j+48]=points
        j+=len(points)-48


def terminal_link(points):
    """Separate a short perpendicular pin link from a long straight."""
    pin=points[-1]
    for j in range(len(points)-2,0,-1):
        q=points[j]
        if abs(pin-q)>16:
            break
        if abs(pin-q)<2 or abs(q-points[j-1])<38:
            continue
        f=(q-points[j-1])/abs(q-points[j-1])
        d=(pin-q)/f
        if abs(d.real)>1.2 or abs(d.imag)<2:
            continue
        if any(abs(((v-q)/f).real)>1.2 or abs(v-q)>abs(pin-q)+.1
               or ((v-q)/f).imag*d.imag<-.1 for v in points[j+1:]):
            continue
        return points[:j+1],f,d
    return points,None,None


def launch_turn(points,heading):
    """Reference for an opposite lane behind the car, subject to live support."""
    if not .85<abs(heading)<1.01:
        return points
    f=heading/abs(heading)
    p=points[0]
    for j,q in enumerate(points[1:],1):
        d=(q-p)/f
        if abs(d)<4:
            continue
        if not -22<d.real<=1 or not 5<abs(d.imag)<23:
            return points
        for m,z in enumerate(points[j+1:],j+1):
            delta=(z-q)/f
            if abs(delta)<1:
                continue
            if delta.real>=0 or abs(delta.imag)>.18*abs(delta.real):
                return points
            if delta.real> -36:
                continue
            # Extend into free space *only* as a sampling frame. There
            # is no implied permission to cut through a centre island.
            sign=1 if d.imag>0 else -1
            radius=9.5
            lead=6
            arc=[p+k*f for k in range(lead)]
            arc.extend(p+f*complex(lead+radius*sin(t),sign*radius*(1-cos(t)))
                       for t in (k*pi/32 for k in range(33)))
            end=(z-arc[-1])/(-f)
            if abs(end.imag)>15 or end.real<42 or end.real>180:
                return points
            tangent=delta.imag/delta.real
            n=ceil(end.real)
            blend=[arc[-1]-f*complex(end.real*t,
                   t*t*((3-2*t)*end.imag+(t-1)*end.real*tangent))
                   for t in (k/n for k in range(1,n))]
            return arc+blend+points[m:]
        break
    return points


class Path:
    def __init__(self, points, speed, sigma=None, *, rolling=False, initial_heading=0j, network=False):
        self.goal=points[-1]
        link=None
        if rolling:
            points=launch_turn(points,initial_heading)
            points,link,delta=terminal_link(points)
        raw=[points[0]]
        total=0
        last=points[0]
        for index,z in enumerate(points[1:],1):
            d=abs(z-last)
            if d<.1:
                continue
            # A single GPS edge can cover an entire bridge. Accept sparse
            # spans only between aligned, independently observed tangents.
            if d>180 and not network:
                before=next((last-q for q in reversed(points[:index-1]) if abs(last-q)>5),None)
                after=next((q-z for q in points[index+1:] if abs(q-z)>5),None)
                # At launch the vehicle supplies the missing upstream
                # tangent only for an aligned, sustained straight road.
                if (rolling and index==1 and d<400 and .85<abs(initial_heading)<1.01
                        and abs(phase(initial_heading/(z-last)))<.10):
                    for q in points[index+1:]:
                        if abs(q-z)<.1:
                            continue
                        if abs(phase((q-z)/(z-last)))>.15:
                            break
                        if abs(q-z)>20:
                            before=initial_heading
                            break
                # A pin can terminate a long, straight bridge edge.
                # Only the rolling planner has independent support checks
                # along that edge and can stop short of an actual gap.
                if rolling and not after and d<400 and abs(z-points[-1])<1:
                    lead=next((last-q for q in reversed(points[:index-1]) if abs(last-q)>20),None)
                    if lead and abs(phase(lead/(z-last)))<.10:
                        after=lead
                if not before or not after or any(abs(phase(q/(z-last)))>.20 for q in (before,after)):
                    raise ValueError("unconfirmed long span")
            if total+d>20000:
                raise ValueError("line discontinuity")
            while len(raw)<=total+d:
                raw.append(last+(z-last)*((len(raw)-total)/d))
            total+=d
            last=z
        if len(raw)<(17 if network else 40):
            raise ValueError("short line")
        if not network:
            lane_connectors(raw)
        if rolling:
            round_hairpins(raw)
        # GPS sometimes ends with a kerb-normal pin connector. Spread small
        # lateral offsets along the final straight instead of diving at the pin.
        if link:
            # Spread a lateral approach over the available straight. Keep
            # metric spacing and stop inside the physical pin tolerance.
            length=min(48,int(abs(points[-1]-points[-2]))-1)
            side=delta.imag-clamp(delta.imag,-1.6,1.6)
            anchor=raw[-length-1]
            for j in range(1,length+1):
                u=j/length
                raw[j-length-1]=anchor+link*complex(j+delta.real*u,side*u**3*(10+u*(6*u-15)))
        elif len(raw)>35 and not network:
            tangent=raw[-18]-raw[-28]
            approach=raw[-1]-raw[-8]
            if abs(tangent)>9.6 and abs(phase(approach/tangent))>.35:
                end=len(raw)-1
                f=tangent/abs(tangent)
                delta=(self.goal-raw[end-28])/f
                if delta.real>=18 and abs(delta.imag)<8:
                    # A pin on a pavement may end the route with a normal
                    # connector. Aim parallel to the road inside the original
                    # physical gate, keeping the actual pin as the goal.
                    side=delta.imag
                    if abs(side)>3:
                        side-=clamp(side,-1.8,1.8)
                    for j in range(1,29):
                        u=j/28
                        raw[end-28+j]=raw[end-28]+f*complex(delta.real*u,side*u*u*u*(10+u*(6*u-15)))
        w=[exp(-j*j/(2*sigma*sigma if sigma else 58)) for j in range(-11,12)]
        w=[x/sum(w) for x in w]
        ext=[raw[0]-j*(raw[1]-raw[0]) for j in range(11,0,-1)]+raw
        ext.extend(raw[-1]+j*(raw[-1]-raw[-2]) for j in range(1,12))
        self.p=[sum(z*b for z,b in zip(ext[i:i+23],w)) for i in range(len(raw))]
        self.end=len(self.p)-1
        self.tangents(speed)

    def tangents(self,speed):
        self.f=[]
        for i in range(self.end+1):
            d=self.p[min(self.end,i+1)]-self.p[max(0,i-1)]
            if abs(d)<.4:
                raise ValueError("route fold")
            self.f.append(d/abs(d))
        self.k=[phase(self.f[min(self.end,i+3)]/self.f[max(0,i-3)])/6 for i in range(self.end+1)]
        self.fast_limit=None
        self.limit=self.speed_envelope(speed)

    def speed_envelope(self,speed,lateral=6.8):
        limits=[min(speed,sqrt(lateral/max(.0001,abs(k)))) for k in self.k]
        limits[-1]=0
        for i in reversed(range(self.end)):
            limits[i]=min(limits[i],sqrt(limits[i+1]**2+12))
        return limits

    def pace_envelope(self,speed):
        if self.fast_limit is None or self.fast_limit[0]!=speed:
            self.fast_limit=speed,self.speed_envelope(speed)

    def project(self,pos,heading,last,*,radius=5):
        i=min(range(max(0,last-4),min(self.end,last+13)+1),key=lambda j:abs(pos-self.p[j]))
        error=(pos-self.p[i])/self.f[i]
        if abs(error)>radius or (heading/self.f[i]).real<.73:
            raise ValueError("lost reference")
        return i,error.imag
