"""Rolling GPS-relative road observations. A route is a sampling frame only."""
from collections import Counter
from dataclasses import dataclass
from math import isfinite, sqrt
from drive import FRAME
from traffic import World

INFILL=(-.8,-.6,-.4,-.2,.2,.4,.6,.8)


def curtain_grade(strips,altitude,pitch):
    """Pitch of an additional ray fan, measured on the current observer frame.

    Fore/aft suspension motion can move an axial beam metres off the road.
    Use the three transverse strips at 9, 23 and 38 m. These only aim rays,
    never supply road support. Match the same calculation in observer.lua.
    """
    x,y,z=strips[2],strips[7],strips[12]
    if any(strips[k+d]<-900 or abs(strips[k+d]-strips[k])>.16
           for k in (2,7,12) for d in (-1,0,1)):
        return
    grade=0. if max(abs(z-x),abs(y-x))<=.09 else (z-x)/29
    if (abs(grade)<=.06 and abs(pitch-grade)>.002 and
            abs(x+.42-altitude-9*grade)<=.15 and abs(y-x-14*grade)<=.08):
        return grade


def stopping(v, age=0, lag=.27, brake=6., accel=5.):
    # Bernard's delayed brake model, including residual power before braking.
    if not all(map(isfinite,(v,age,lag,brake,accel))) or min(v,age,lag,accel)<0 or brake<=0:
        return float('inf')
    t=age+lag
    return v*t+.5*accel*t*t+(v+accel*t)**2/(2*brake)


def speed_limit(room, age=0, brake=6., accel=5., lag=.27):
    # Positive root of stopping(v) = room. No acceleration credit.
    if not isfinite(room) or room<=stopping(0,age,lag,brake,accel):
        return 0.
    t=age+lag
    return sqrt(2*brake*room+brake*(accel+brake)*t*t)-(accel+brake)*t


@dataclass
class Row:
    station: int
    stamp: float
    ground: list

    def bounds(self, expected, tolerance, side):
        bands=self.intervals(expected,tolerance,side)
        if bands:
            return bands[0]

    def bevel(self, side, edge, height, reach):
        """Measured kerb face under the outer corner of an inward sweep.

        A bevel is too steep for a lane, but can support a tyre already
        part way up it. Never infer a ramp from two flat returns at
        different levels or extrapolate beyond the last measured point.
        """
        pitch=14.4/len(self.ground)
        if not 0<reach<=.81 or pitch>.8:
            return False
        k=round((edge+6.4)/pitch)
        if not 0<=k<len(self.ground) or abs(k*pitch-6.4-edge)>.01:
            return False
        base,normal=self.ground[k]
        if abs(base-height)>.075 or abs(normal)>.10:
            return False
        last=base
        slope=False
        for d in range(1,round(.8/pitch)+1):
            key=k+side*d
            if not 0<=key<len(self.ground):
                return False
            z,m=self.ground[key]
            if not (-.04<=side*m<=.36 and -.015<=z-last<=.36*pitch+.015
                    and -.015<=z-base<=.21):
                return False
            slope|=side*m>=.18
            if d*pitch+.001>=reach and slope and z-base>=.03:
                return True
            last=z
        return False

    def intervals(self, expected, tolerance, side, deck=None, *, occupied_bias=None):
        # Find the connected interval nearest the previous wheel tracks.
        # Bank-corrected steps keep a constant crossfall distinct from a kerb.
        cells=self.ground
        pitch=14.4/len(cells)
        def shallow_dip(k,z,m):
            # At fine pitch a gutter can have a steep face but almost no
            # depth. Require two measured, gently banked samples on each
            # side, and a genuine local minimum. Never fill a missing ray.
            if not (pitch<=.4 and .18<=abs(m)<=.21 and 2<=k<len(cells)-2):
                return False
            for j in (k-2,k-1,k+1,k+2):
                h,n=cells[j]
                if not (abs(n)<.09 and abs(h-expected)<tolerance and
                        0<=h-z<=min(.08,.12*pitch*abs(j-k))):
                    return False
            return True
        # On a narrow drainage channel the ray normals describe the
        # individual faces. Integrating those slopes across the sample
        # spacing can falsely create a step. Check actual depths between
        # two pairs of level, deck-matched returns on the same fine row.
        dips=set()
        if deck is not None and pitch<=.4:
            for k,(z,m) in enumerate(cells):
                if k<2 or not .18<=abs(m)<=.45 or k in dips:
                    continue
                end=k
                while end<len(cells) and .18<=abs(cells[end][1])<=.45:
                    end+=1
                if (end-k)*pitch>.401 or end+1>=len(cells):
                    continue
                sides=[cells[t] for t in (k-2,k-1,end,end+1)]
                if any(abs(n)>.075 or abs(h-deck)>.08 or
                       abs(h-expected)>=tolerance for h,n in sides):
                    continue
                low=min(h for h,_ in sides)
                high=max(h for h,_ in sides)
                floor=[h for h,_ in cells[k:end]]
                if (high-low<=.04 and max(floor)<=low+.003 and
                        .035<=low-min(floor) and high-min(floor)<=.11 and
                        all(abs(h-expected)<tolerance for h in floor)):
                    dips.update(range(k,end))
        choices=[k for k,(z,m) in enumerate(cells)
                 if z>-900 and abs(z-expected)<tolerance and
                 (abs(m)<.18 or k in dips or shallow_dip(k,z,m))]
        if not choices:
            return []
        # Connected components, not the nearest individually supported
        # sample. A raised median can be wide enough for the entire car.
        groups=[]
        for k in choices:
            if groups:
                last=groups[-1][-1]
                h,m=cells[last]
                z,n=cells[k]
                if k==last+1 and (abs(z-h-pitch*.5*(m+n))<=.125 or
                                  (k in dips or last in dips) and abs(z-h)<=.11):
                    groups[-1].append(k)
                    continue
            groups.append([k])
        def coord(k):
            return round(pitch*k-6.4,2)
        usable=[]
        for group in groups:
            left,right=group[0],group[-1]
            # Reject the upper lip of a measured step next to a broad,
            # continuous lower strip. Only compare neighbouring cells.
            raised=False
            for other in groups:
                if other is group or pitch*(len(other)-1)<2.4-1e-5:
                    continue
                a,b=(left,other[-1]) if other[-1]<left else (right,other[0])
                if abs(a-b)>1:
                    # Bevelled kerbs can present a short ramp connecting
                    # flat surfaces. Never bridge missing ground samples.
                    if (abs(a-b)*pitch>1.65 or
                            any(h<-900 or abs(m)<.18 for h,m in cells[min(a,b)+1:max(a,b)])):
                        continue
                step=cells[a][0]-cells[b][0]-(a-b)*pitch*.5*(cells[a][1]+cells[b][1])
                if .125<step<.55:
                    raised=True
            if raised:
                # An already occupied full-width lane crossing above a
                # lower shoulder may itself be the higher strip. Require
                # agreement with the directed deck and the last section.
                centre=round(6.4/pitch)
                if (deck is None or centre not in group
                        or coord(right)-coord(left)<4.0
                        or abs(cells[centre][0]-expected)>.105):
                    continue
                delta=cells[centre][0]-deck
                if abs(delta)>.075:
                    # A continuous carriageway can sit above a lower
                    # shoulder. Only reconcile a small deck bias on the
                    # occupied lane. Never bridge the step or a hole.
                    if not (occupied_bias is not None and .070<=occupied_bias<=.105
                            and abs(delta)<=.105 and abs(delta-occupied_bias)<=.025
                            and abs(cells[centre][0]-expected)<=.055
                            and coord(left)+1.25<=min(0,side)
                            and coord(right)-1.25>=max(0,side)):
                        continue
            lo,hi=coord(left),coord(right)
            mid=min(group,key=lambda k:abs(coord(k)-side))
            height=cells[mid][0]
            cost=max(0,side-hi,lo-side)+abs(height-expected)+2*max(0,2.5-(hi-lo))
            usable.append((cost,lo,hi,height))
        return [v[1:] for v in sorted(usable)]


class Corridor:
    def __init__(self,road,end,log=None):
        self.road,self.end,self.log=road,end,log
        self.world=World()
        self.rows={}
        self.hits={}
        self.confirmed=set()
        self.bands={}
        self.shallow={}
        self.shallow_clear=None
        self.last_clear=None
        self.token=None
        self.sensor=None
        self.request=-100
        self.ready=-1
        self.last_scan=-1
        self.transient=[]
        self.ramp=-1
        self.crests={}
        self.breaks=[]
        self.checked=-1
        self.refine=False
        self.parking=False
        self.deep=False
        self.pinched=None
        self.rear={}
        self.poses={}
        self.terminal={}
        self.stop_scan=None
        self.batch=0
        self.period=5
        self.sprint=False
        self.full_send_car=False
        self.kerb_release=False
        self.kerb_start=None
        self.flat_out=self.long_range=False
        self.aim=0.
        self.measured_pitch=None
        self.sight=None
        self.long_batch=-1

    def ahead(self,s,i):
        # Never substitute the map for a measurement. Use it only to
        # decide whether the observer should spend another strip per tick.
        r=self.road
        return (self.sprint and s.speed>=18 and not self.parking
                and self.end-i>99 and hasattr(r,'deck') and abs(s.fz)<.06
                and (not hasattr(r,'junction') or r.junction[i]>99 or
                     # Measure the far side *before* an open straight
                     # crossing. Do not drop to the short scan for the
                     # whole approach. A survey grants no right of way.
                     (self.full_send_car and self.flat_out and not self.world.tracks
                      and not self.hits and not self.transient and not self.crests
                      and not s.air and self.end-i>164 and abs(s.fz)<.035
                      and max(map(abs,r.k[i:i+125]))<.004))
                and max(map(abs,r.k[i:i+100]))<.006)

    def visible(self,s):
        # Ages, coverage and clearance must still hold between replans.
        if not self.sprint or self.sight is None or not 0<=s.t-self.world.stamp<=.15:
            return 86.
        w=self.world
        moved=abs(complex(s.x,s.y)-w.origin)
        paired=(self.long_batch>=0 and self.ready==self.long_batch and
                0<=s.seq-self.ready<=6 and self.axial_clear)
        # An early positive return can reduce braking room before the
        # first long support batch arrives. A negative one cannot extend it.
        return max(0.,min((280. if self.long_range else 160.) if paired else 86.,self.sight-moved-2.))

    def in_beams(self,j,y,width):
        # Dense forward curtain spans +/-1.8 m. No passing, corner cutting,
        # vertical extrapolation over a crest, or credit for an adjacent deck.
        r,w=self.road,self.world
        q=(r.p[j]+1j*y*r.f[j]-w.origin)/w.forward
        pitch=w.pitch if self.measured_pitch is None else self.measured_pitch
        return (0<q.real<=(280 if self.long_range else 160) and abs(q.imag-q.real*self.aim)+width*(1+abs(self.aim))<=(3. if self.long_range else 1.8) and
                abs(r.deck[j]+.42-w.altitude-q.real*pitch)<=.42)

    def pass_sections(self,i,indices):
        """Spend distant slots on shorter opposing-lane chords around bends.

        Both observers stop the sweep when successive tangents have a
        dot product below .94. Insert intermediate samples without moving
        any original station in the retained prefix. Keep the same 29-strip
        budget, including the three interleaved rows near the car.
        """
        f=self.road.f
        result=[]
        for j in indices:
            while (result and result[-1]>=i+32 and j-result[-1]>=4 and
                   (f[result[-1]]*f[j].conjugate()).real<.95):
                last=result[-1]
                # Leave at least two metres on each side. A one-station
                # chord may be shorter than the observer's one-metre floor.
                mid=j-2
                while mid>last+2 and (f[last]*f[mid].conjugate()).real<.95:
                    mid-=1
                result.append(mid)
                if len(result)==26:
                    return result
            result.append(j)
            if len(result)==26:
                break
        return result

    def restart_offset(self,s,i):
        """A stopped Full Send car nearly parallel to an outer road edge."""
        r=self.road
        if (self.full_send_car and self.pinched==i and self.parking and self.refine
                and 2<=i<self.end-25
                and s.planar<.14 and not s.air and abs(s.fz)<.08 and hasattr(r,'deck')
                and (complex(s.fx,s.fy)/r.f[i]).real>.99):
            offset=((complex(s.x,s.y)-r.p[i])/r.f[i]).imag
            if 2.5<=abs(offset)<=3.6:
                return offset

    def ask(self,s,i):
        if s.seq-self.request<self.period:
            return
        if self.pinched is not None and (self.pinched!=i or s.planar>=.14):
            self.pinched=None
        # A latched stationary check cannot authorize more motion. Keep
        # one ordinary road pair for reacquisition and spend the remaining
        # fourteen slots on the actual footprint and original pin.
        checking=self.stop_scan is not None
        rear=not checking and self.parking and s.planar<.14 and abs(s.fz)<.08
        fine=not checking and self.refine and s.planar<9
        self.period=6 if fine else 5
        distances=(2,5,9,14,19,25,32) if fine else (2,5,9,14,19,25,32,40,49,60,73,86)
        # At rest retain six rear probes and two full-resolution
        # front rows plus two farther sections. Keep the existing
        # observer limit of sixteen strips in both configurations.
        # On two-way roads the forward chassis rays can point well
        # above a downhill lane. Ask for the deck for a separate
        # segmented vehicle sweep. This never extends axial braking room.
        left=getattr(self.road,'opposing',{}).get(1,())
        from bisect import bisect_left
        near=bisect_left(left,i-6)
        passing=moving=False
        if (self.full_send_car and self.flat_out and not rear and not fine
                and 3<s.planar and self.end-i>164 and near<len(left)
                and left[near]<i+72 and hasattr(self.road,'deck')):
            # The previous traffic scan can aim a survey, never clear it.
            # Keep the normal distant cadence unless a moving lead needs
            # opposing-lane evidence. No additional observer requests.
            f=self.road.f[i]
            for a in self.world.tracks.values():
                if a.pedestrian or a.police or not 0<=s.t-a.stamp<.3:
                    continue
                q=(a.pos-self.road.p[i])/f
                if abs(q)<92 and q.real>2:
                    passing=True
                    if abs(q.imag)<14 and (a.velocity/f).real>1:
                        moving=True
                        break
        urgent=(self.full_send_car and not fine and not rear and self.end-i>=86
                and s.planar>4 and self.request<0 and hasattr(self,'floor'))
        if urgent:
            # Start with *new* braking-distance coverage. The old 86 m
            # recovery batch forced a brake above ~28 m/s even on an
            # empty highway, then needed a second complete sensor cycle.
            # Keep the same near rows. Six more rows buy a 164 m check
            # in three frames, still under the ordinary eight-row budget.
            self.period=3
            if self.end-i>=164 and self.ahead(s,i):
                distances+=tuple(range(99,165,13))
        elif passing or self.ahead(s,i):
            distances+=(99,112,125,138,151)
            if self.flat_out and self.end-i>151:
                distances+=tuple(range(164,269,13))
        if rear:
            distances=distances[:4 if fine else 6]
        # A stationary .4 m pitch can miss the last part of the tyre
        # margin. Alternate a fresh .2 m pitch over the first two rows
        # with the ordinary complete rear and forward sweep. Never extend
        # a measurement or merge cells from different batches.
        # A steep grade vetoes reversing, not a forward observation.
        park=self.parking and fine and s.planar<.14
        deep=park and self.deep
        self.deep=park and not deep
        # At a pinched shoulder the forward sweep after backing starts
        # behind us. Resolve the missing stations on the same route.
        # Alternate with the complete rear survey, as for a deep scan.
        restart=deep and rear and self.restart_offset(s,i)
        if restart:
            distances=(-2,-1,0,1,3)
            self.period=5  # fifteen strips at three per observer frame
        elif deep:
            distances=(2,5)
        kerb=not rear and self.end==self.road.end and getattr(self.road,'kerb_bound',None) and self.end-i<=40
        if kerb and not fine:
            # Keep every step within the grade/coverage limit. Four
            # .4 m rows fit one ordinary 16-strip observer request.
            distances=(4,9,16,24,34,40)
        indices=[self.end] if checking else sorted({min(i+d,self.end) for d in distances})
        r=self.road
        if moving and not urgent:
            indices=self.pass_sections(i,indices)
        values=[s.epoch,s.seq,self.token]
        self.poses={k:v for k,v in self.poses.items() if s.seq-k<=15}
        if rear and not deep:
            p,f=complex(s.x,s.y),complex(s.fx,s.fy)
            f/=abs(f)
            self.poses[s.seq]=p,f
            for d in (1,3,5):
                for shift in (0,.8):
                    q=p+f*complex(-d,shift)
                    tag=25000+d
                    values.extend((-tag-1 if shift else tag,q.real,q.imag,f.real,f.imag))
        # When braking beside a kerb the outer tyre needs support sooner
        # than the last 9 m. Spend freed look-ahead slots on half-pitch
        # rows, without shortening the sweep or displacing rear probes.
        paired=len(indices) if restart else 2 if rear and fine else 3
        extra=0
        if kerb and not fine:
            paired=min(len(indices),16-len(indices))
            # Resolve the tyre margin beyond the last measured .8 m
            # cell. Retain the whole forward horizon and terminal slots.
            extra=max(0,(16-len(indices)-paired)//2)
        for n,j in enumerate(indices):
            z,f=r.p[j],r.f[j]
            values.extend((j,z.real,z.imag,f.real,f.imag))
            if n<paired:
                # Interleave a second strip at half pitch near the car.
                # Its negative tag pairs both measurements in this batch.
                phases=(.8,.4,1.2) if fine or n>=len(indices)-extra else (.8,)
                if restart:
                    # The two rear stations supplement the separate
                    # chassis-aligned reverse survey. Resolve the road
                    # under and ahead of the stopped car at .4 m.
                    phases=() if j==i-2 else (.8,) if j==i-1 else (.8,.4,1.2)
                elif deep:
                    phases+=(.2,.6,1.,1.4)
                for layer,shift in enumerate(phases):
                    q=z+shift*1j*f
                    values.extend((-j-1-30000*layer,q.real,q.imag,f.real,f.imag))
        if hasattr(r,'deck') and self.end==r.end and self.end-i<=24 and not rear:
            from terminal import strips
            # Fill unused slots as road look-ahead runs out. Never add a
            # parked survey, a second observer or a longer scan batch.
            count=(16-(len(values)-3)//5)//(4 if kerb else 2)
            # While moving refresh the braking footprint first. At rest
            # include the outer sections for comparison with nearby sites.
            first, end = (3,12) if s.planar>=.14 else (0,17)
            if self.full_send_car and s.planar>=.14 and i>=self.end-5 and s.fz>.12:
                # Leave room to prove a stopped footprint uphill before
                # committing the final metres. Never remove the near strips.
                end=14
            if kerb:
                # Runout is 1.85 m. Cover the rotated hull on either
                # side, refreshing those rows even during the rest gate.
                first,end=2,11
            if checking:
                first,end=self.stop_scan
            if not first<=self.batch<end:
                self.batch=first
            count=min(count,end-self.batch)
            for strip in strips(r,self.batch,count,fine=kerb):
                values.extend(strip)
            self.batch=self.batch+count if self.batch+count<end else first
            self.period=((len(values)-3)//5+2)//3
        # Negative tokens signal a preempting batch on the request
        # side only. Response identity and freshness checks never change.
        if urgent:
            values[2]=-self.token
        values.append(values[2])
        if self.sensor is None:
            FRAME.with_name('look').write_text(' '.join(map(str,values)))
        else:
            self.sensor.request(values)
        self.request=s.seq

    def accept(self,s,raw):
        a=raw.split()
        if len(a)<25 or len(a)>(585 if self.flat_out else 405 if self.sprint else 325) or (len(a)-5)%20:
            return False
        if a[0]!=s.epoch or a[2]!=str(self.token) or a[-1]!=a[2]:
            return False
        seq=int(a[-2])
        if not self.ready<seq<=s.seq or not 0<=s.seq-int(a[1])<=15 or int(a[1])<getattr(self,'floor',0):
            return False
        pending=[]
        for j in range(3,len(a)-2,20):
            tag=int(a[j])
            layer,st=divmod(-tag-1,30000) if tag<0 else (-1,tag)
            t,*v=map(float,a[j+1:j+20])
            if not ((0<=st<=self.end or 22000<=st<=22016 or st in (25001,25003,25005))
                    and 0<=s.t-t<.55 and all(map(isfinite,v))):
                return False
            cells=list(zip(v[::2],v[1::2]))
            if tag<0:
                if not pending or pending[-1].station!=st or len(pending[-1].ground)!=9*(layer+1):
                    return False
                row=pending[-1]
                if layer==0:
                    row.ground=[v for pair in zip(row.ground,cells) for v in pair]
                elif layer==1:
                    row.ground.extend(cells)
                elif layer==2:
                    extra=[v for pair in zip(row.ground[18:],cells) for v in pair]
                    row.ground=[v for pair in zip(row.ground[:18],extra) for v in pair]
                elif 3<=layer<=6:
                    row.ground.extend(cells)
                    if layer==6:
                        groups=(row.ground[k:k+9] for k in range(36,72,9))
                        extra=[v for group in zip(*groups) for v in group]
                        row.ground=[v for pair in zip(row.ground[:36],extra) for v in pair]
                else:
                    return False
                row.stamp=min(row.stamp,t)
            else:
                pending.append(Row(st,t,cells))
        if any(len(row.ground) not in (9,18,36,72) for row in pending):
            return False
        self.rows.update((row.station,row) for row in pending if row.station<=self.end)
        self.terminal.update((row.station-22008,row) for row in pending if 22000<=row.station<=22016)
        if int(a[1]) in self.poses:
            self.rear_pose=self.poses[int(a[1])]
            self.rear={row.station-25000:row for row in pending if 25000<row.station<25006}
        self.ready=seq
        self.long_batch=seq if len(a)>325 else -1
        if self.log:
            print(raw.strip(),file=self.log)
        return True

    def reverse_support(self,s,k):
        if set(self.rear)!={1,3,5}:
            return False
        p,f=self.rear_pose
        if abs(complex(s.x,s.y)-p)>.1 or abs(complex(s.fx,s.fy)-f)>.025:
            return False
        h=s.z-.42
        for d in (1,3,5):
            row=self.rear[d]
            if len(row.ground)!=18 or not 0<=s.t-row.stamp<.52:
                return False
            # Envelope of the starting and final rectangles at each
            # cross section. At most 0.27 radians of rotation.
            y=k*2.7*(d-1.35)
            lo,hi=min(y,0)-1.35,max(y,0)+1.35
            for left,right,z in row.intervals(h,.32,0):
                if left<=lo and hi<=right:
                    h=z
                    break
            else:
                return False
        return True

    def request_survey(self,s,i):
        if self.token is None:
            import secrets
            self.token=self.sensor.token if self.sensor else secrets.randbelow(999999999)+1
        self.ask(s,i)

    def update(self,s,i,scan):
        self.request_survey(s,i)
        try:
            self.accept(s,self.sensor.road if self.sensor else FRAME.with_name('road').read_text())
        except FileNotFoundError:
            pass
        if scan[0]==self.last_scan:
            return False
        raw=self.sensor.world if self.sensor else FRAME.with_name('world').read_text()
        if not raw.strip() or int(raw.split(None,1)[0])!=scan[0]:
            return False
        self.world.full_send_car=self.full_send_car
        self.world.refresh(s,raw)
        self.rays(s,i,scan)
        return True

    def rays(self,s,i,scan):
        w=self.world
        self.aim=0.
        if len(scan)==36:
            if not (self.full_send_car and 2e9<scan[30]<3e9 and abs(scan[32])<=.025):
                raise ValueError('invalid road fan')
            self.aim=scan[32]
            scan=scan[:32]+scan[33:]
        if w.seq!=scan[0] or not 0<=s.t-w.stamp<.25:
            raise ValueError("unsynchronised scan")
        if w.ramp_entry(s):
            self.ramp=i+16
        self.last_scan=w.seq
        self.near_clear=all(d==100 for d in (*scan[1:10],*scan[22:30]))
        # Extra fields occur before the unchanged last three rear distances.
        # Never grant a long sightline for old, untagged or mismatched data.
        self.sight=None
        self.measured_pitch=None
        if (self.full_send_car and self.flat_out and len(scan)==35 and
                scan[30]%1 and (58<=scan[31]<=280 or scan[31]==300)):
            grade=curtain_grade(w.strips,w.altitude,w.pitch)
            if grade is not None and scan[30]==2000000000+self.token+(.5 if grade==0 else .25):
                self.measured_pitch=grade
        self.long_range=(self.flat_out and len(scan)==35 and
                         (scan[30]==2000000000+self.token or self.measured_pitch is not None)
                         and (58<=scan[31]<=280 or scan[31]==300))
        if self.long_range or (self.sprint and len(scan)==35 and scan[30]==1000000000+self.token
                and (58<=scan[31]<=160 or scan[31]==200)):
            self.sight=scan[31]
            self.axial_clear=self.near_clear
        self.transient=[]
        # A downhill grade break can return the same transverse face
        # on every static ray. Track only bins exclusively seen as part
        # of a wide, nearly level band on two distinct sweeps.
        broad=False
        if w.pitch<-.08 and len(scan) in (33,35):
            rays=(*scan[3:22:3],*scan[22:30])
            broad=9<min(rays) and max(rays)<30 and max(rays)-min(rays)<.13
        central=(*scan[3:10:3],*scan[22:30])
        shallow=(-.08<=w.pitch<0 and len(scan) in (33,35)
                 and 20<min(central) and max(central)<58 and max(central)-min(central)<.05)
        def obstacle(q,d):
            key=round(q.real*2),round(q.imag*2)
            if key in self.hits and self.hits[key][1]<s.t:
                self.confirmed.add(key)
            height=w.altitude+.68+d*w.pitch
            if shallow and key not in self.hits:
                self.shallow[key]=s.t
            elif not shallow or key in self.confirmed:
                self.shallow.pop(key,None)
            if not broad:
                self.bands.pop(key,None)
            elif key not in self.hits:
                self.bands[key]=(q,height,s.t,w.origin,False)
            elif key in self.bands:
                a,h,t,o,_=self.bands[key]
                if abs(height-h)>.025 or abs(q-a)>.55 or s.t-t>.55:
                    self.bands.pop(key)
                elif abs(o-w.origin)>1:
                    self.bands[key]=(a,h,t,o,True)
            self.hits[key]=(q,s.t,height)
        for n,y in enumerate((-1,0,1,-3,3,-6,6)):
            for group in range(3):
                d=scan[1+3*n+group]
                if not 0<=d<=58:
                    continue
                y0=max(-1,min(1,y))
                d/=abs(w.forward)**2
                q=w.origin+w.forward*complex(d,y0+(d-2.85)*(y-y0)/55.15)
                if group==2:
                    obstacle(q,d)
                elif group or not any(not a.pedestrian and abs(q-a.pos)<3.4 for a in w.tracks.values()):
                    self.transient.append((q,.65 if group else 1.2))
        for y,d in zip(INFILL,scan[22:-3]):
            if 0<=d<=58:
                d/=abs(w.forward)**2
                obstacle(w.origin+w.forward*complex(d,y),d)
        pos=complex(s.x,s.y)
        # A single distant transverse return on a shallow descent can
        # straddle the ordinary clearance beams. Retest the centre only
        # at rest, using independent road batches and two dense sweeps.
        prior=self.shallow_clear
        self.shallow_clear=None
        if (self.shallow and s.planar<.14 and abs(w.pitch)<.04 and
                len(scan) in (33,35) and min(scan[12:22:3])>=15 and
                all(d==100 for d in central)):
            clear={key for key,stamp in self.shallow.items()
                   if key not in self.confirmed and s.t-stamp>.5
                   and self.clear_seam(s,self.hits[key],scan,dense=True)}
            if prior and self.ready>prior[2] and .06<w.stamp-prior[0]<=.21:
                both=clear & prior[1]
                counts=Counter(self.shallow[key] for key in both)
                for key in both:
                    if counts[self.shallow[key]]>=4:
                        self.hits.pop(key)
            self.shallow_clear=w.stamp,clear,self.ready
        # At rest, corroborate twice through the dense centre beams.
        # Keep outer returns and any bin with isolated evidence sticky.
        before=self.last_clear
        self.last_clear=None
        if (len(self.bands)>=5 and s.planar<.14 and abs(w.pitch)<.04 and
                len(scan) in (33,35) and all(d==100 for d in (*scan[3:22:3],*scan[22:30]))):
            groups=Counter((t,self.hits[k][1]) for k,(_,_,t,_,seen)
                           in self.bands.items() if seen)
            clear={key for key,(_,_,t,_,seen) in self.bands.items()
                   if seen and groups[t,self.hits[key][1]]>=5 and s.t-self.hits[key][1]>.5 and
                   self.clear_seam(s,self.hits[key],scan,dense=True)}
            if before and .06<w.stamp-before[0]<=.21:
                for key in clear & before[1]:
                    self.hits.pop(key)
            self.last_clear=w.stamp,clear
        self.hits={k:v for k,v in self.hits.items()
                   if s.t-v[1]<18 and abs(v[0]-pos)<88 and
                   (k in self.confirmed or s.t-v[1]<.5 or not self.clear_seam(s,v,scan))}
        self.confirmed.intersection_update(self.hits)
        if self.shallow:
            self.shallow={k:t for k,t in self.shallow.items() if k in self.hits}
        if self.bands:
            self.bands={k:v for k,v in self.bands.items() if k in self.hits}

    def clear_seam(self,s,hit,scan,*,dense=False):
        # Downward rays can strike a vertical seam in the road. Require
        # both fresh, flat support beneath the return and a later clear
        # beam at bumper height through the same patch of road.
        q,_,height=hit
        w=self.world
        x=(q-w.origin)/w.forward
        if not 3<x.real<40 or not .55<w.altitude+.68+x.real*w.pitch-height<1.45:
            return False
        if dense and (abs(x.imag)>1.35 or x.real>12):
            return False
        for n,y in enumerate((-1,0,1,-3,3,-6,6)):
            y0=max(-1,min(1,y))
            line=y0+(x.real-2.85)*(y-y0)/55.15
            if abs(x.imag-line)<.13 and scan[3+3*n]>x.real+1:
                break
        else:
            if not dense or not any(abs(x.imag-y)<=.1 and d>x.real+1
                                    for y,d in zip(INFILL,scan[22:30])):
                return False
        for j,row in self.rows.items():
            if s.t-row.stamp>.35:
                continue
            a=(q-self.road.p[j])/self.road.f[j]
            if abs(a.real)>.8:
                continue
            pitch=14.4/len(row.ground)
            k=round((a.imag+6.4)/pitch)
            if 0<k<len(row.ground)-1 and all(abs(z-height)<.115 and abs(m)<.06
                                              for z,m in row.ground[k-1:k+2]):
                return True
        return False

    def check_grade_breaks(self,i,now):
        # A badly modelled deck can hide a sharp transverse step between
        # sparse samples. Use two independent batches to slow down, never
        # to override the wheel support or obstruction checks.
        if self.ready==self.checked or not hasattr(self.road,'deck'):
            return
        self.checked=self.ready
        samples=[]
        for j,row in sorted(self.rows.items()):
            if not i<j<=i+(268 if self.flat_out else 151 if self.sprint else 88) or not 0<=now-row.stamp<=.72:
                continue
            scale=len(row.ground)//9
            cells=[row.ground[m*scale] for m in (3,4,5)]
            if all(h>-900 and abs(slope)<=.18 for h,slope in cells):
                samples.append((j,row.stamp,sorted(h for h,_ in cells)[1]))
        hits=[]
        deck=self.road.deck
        for n,(j,t,z) in enumerate(samples):
            for k,u,h in samples[n+1:]:
                if k-j>10:
                    break
                delta=h-z-(deck[k]-deck[j])
                if abs(delta)>.45 or (k-j<=5 and abs(delta)>.28 and abs(h-z)>.22):
                    stamp=max(t,u)
                    hits.append((j,k,delta,stamp))
                    if any(abs(j-a)<=4 and abs(k-b)<=4 and d*delta>0 and stamp>old+.001
                           for a,b,d,old in self.breaks):
                        self.crests[j]=min(8.,self.crests.get(j,8.))
        self.breaks=hits

    def grades(self,i,bands):
        # A convex grade break can unload all four tyres even on a
        # straight. Compare two successive grade estimates on either
        # side of a common sample. Keep the brake point as it passes
        # inside the near field where the first derivative disappears.
        self.crests={j:v for j,v in self.crests.items() if i-9<=j<=i+(268 if self.flat_out else 151 if self.sprint else 88)}
        profile=[(j,spans[0][2]) for j,spans,_ in bands]
        left=right=0
        for n,(j,h) in enumerate(profile):
            while left+1<n and profile[left+1][0]<=j-9:
                left+=1
            while right+1<len(profile) and profile[right][0]<j+9:
                right+=1
            a,z=profile[left]
            b,w=profile[right]
            if min(j-a,b-j)<8:
                continue
            before,after=(h-z)/(j-a),(w-h)/(b-j)
            change=before-after
            if change>.067 and -.32<after<before<.32:
                # Sparse samples bound average curvature, and can smear
                # a sharp break across the gap. Budget 4 m/s^2 over a
                # five metre transition at the measured grade change.
                cap=sqrt(20/change)
                self.crests[j]=min(cap,self.crests.get(j,cap))

    def shoulder(self,s,i,e,bands):
        """Borrow at most one tyre margin on a measured outside shoulder.

        Never merge two carriageways. A low lip must lead to a level
        outside strip all the way to the last ray on consecutive rows.
        Keep the measured centre height, obstacle sweeps and lane limits.
        """
        r,w=self.road,self.world
        if (s.planar>=9 or not .14<s.speed or s.air or abs(s.fz)>.06 or
                self.parking or self.ramp>=i or self.crests or self.hits or
                self.transient or self.shallow or w.tracks or not -.9<=e<=.4 or
                self.end-i<45 or not hasattr(r,'opposing') or -1 not in r.opposing or
                any(i-12<=j<=i+24 for j in r.opposing[-1]) or
                r.junction[i]<32 or any(a[i]<32 for a in r.split.values()) or
                not 0<=s.seq-self.ready<=6 or not 0<=s.seq-w.seq<=4 or
                w.gaps[-1]<2 or not 0<=s.t-w.stamp<.16):
            return
        previous=None
        for j,spans,age in bands:
            if j-i>10 or r.ids[j]!=r.ids[i]:
                break
            row=self.rows[j]
            lo,hi,z=spans[0]
            cells=row.ground
            pitch=14.4/len(cells)
            # Only the occupied deck, with a low right kerb and at least
            # 2.4 m of measured plateau outside it. Never use sparse rows.
            if (age>.36 or pitch>.8 or not -3.2<=lo<=-1.6 or hi<1.6
                    or abs(z-r.deck[j])>.09):
                previous=None
                continue
            k=round((lo+6.4)/pitch)
            outside=cells[:k]
            inside=cells[k:round(6.4/pitch)+1]
            h=inside[0][0]
            lip=outside[-1][0]-h
            if (not .125<lip<=.15 or abs(h-r.deck[j])>.09 or
                    any(abs(m)>.08 or abs(a-h)>.07 for a,m in inside) or
                    any(abs(m)>.08 or abs(a-h-lip)>.035 for a,m in outside)):
                previous=None
                continue
            if previous is not None:
                last,edge,prior,step=previous
                if j-last<=4 and abs(lo-edge)<=.4 and abs(lip-step)<=.02:
                    for segment,left in ((prior,edge),(spans,lo)):
                        _,right,height=segment[0]
                        segment[0]=(round(left-.8,2),right,height)
            previous=j,lo,spans,lip

    def occupied_kerb(self,s,i,e,bands):
        """Release an already straddled right tyre from rest, towards the lane.

        Require the chassis lift and a pair of measured ledges under the
        outer corner. The planner must constrain this exit to a slow inward
        trajectory. Do not change the gaps, rear survey or stored rows.
        """
        r,w=self.road,self.world
        p=complex(s.x,s.y)
        prior=self.kerb_start
        if prior:
            t,q,offset,original=prior
            if not (0<=s.t-t<=4 and abs(p-q)<=5 and offset-.3<=e<=-1.15
                    and not s.air and -.08<=s.speed and s.planar<=3.5):
                self.kerb_start=prior=None
        if (not -2.8<=e<=-1.15 or getattr(s,'air',True) or abs(s.fz)>.14 or s.speed<-.08 or
                s.planar>3.5 or self.ramp>=i or self.crests or self.transient or
                self.end-i<45 or not hasattr(r,'opposing') or -1 not in r.opposing or
                any(i-12<=j<=i+24 for j in r.opposing[-1]) or
                r.junction[i]<32 or any(a[i]<32 for a in r.split.values()) or
                not 0<=s.seq-self.ready<=6 or not 0<=s.seq-w.seq<=4 or
                not 0<=s.t-w.stamp<.16 or len(bands)<2 or bands[0][0]-i>2 or
                any(abs(a.pos-p)<28 for a in w.tracks.values())):
            return
        axis=complex(s.fx,s.fy)/r.f[i]
        if axis.real<.94 or axis.imag<-.18:
            return
        for q,_,_ in self.hits.values():
            d=(q-p)/r.f[i]
            if -3<=d.real<=14 and abs(d.imag)<=4:
                return
        # Correct for the longitudinal fraction of a station. On a
        # descent the rounded station alone could imply a false lift.
        advance=((p-r.p[i])/r.f[i]).real
        grade=(r.deck[i+2]-r.deck[i])*.5
        lift=s.z-.42-r.deck[i]-advance*grade
        if not prior and (not self.parking or s.planar>=.14 or
                          abs(advance)>.85 or not .045<=lift<=.16):
            return
        margins=[]
        for j,spans,age in bands:
            if j-i>5:
                break
            lo,hi,z=spans[0]
            cells=self.rows[j].ground
            pitch=14.4/len(cells)
            if (age>.43 or pitch>(.8 if prior else .4) or r.ids[j]!=r.ids[i] or
                    not -3.6<=lo<=-1.6 or hi<1.6 or abs(z-r.deck[j])>.065):
                return
            k=round((lo+6.4)/pitch)
            h=cells[k][0]
            lip=cells[k-1][0]-h
            outside=cells[k-1-round(.8/pitch):k]
            if (not .125<lip<=.23 or abs(h-r.deck[j])>.06 or
                    any(abs(m)>.08 or abs(a-h)>.06 for a,m in cells[k:round(6.4/pitch)+1]) or
                    any(abs(m)>.08 or abs(a-h-lip)>.035 for a,m in outside)):
                return
            edge=round(lo-pitch,2)
            if prior and abs(edge-original)>.21:
                return
            if margins and (abs(edge-margins[0][1])>.21 or abs(lip-margins[0][2])>.03):
                return
            margins.append((spans,edge,lip))
        if len(margins)<2 or bands[len(margins)-1][0]-i<4:
            return
        if not prior:
            # Project the same front outside corner as the car sweep
            # (Planner.half, Planner.wide), without its comfort margin.
            if not 0<e+2.65*axis.imag-margins[0][1]<1.15*axis.real:
                return
            self.kerb_start=s.t,p,e,margins[0][1]
        elif e>offset:
            # Once the tyre moves inward, never reopen its old offset.
            self.kerb_start=t,prior[1],e,original
        self.kerb_release=True
        for spans,edge,_ in margins:
            spans[0]=(round(edge-.8,2),*spans[0][1:])

    def wide_surface(self,s,i,e,bands):
        """Add verified outside ground on either side of the occupied deck.

        The observer reports height and slope, not material. Treat an
        uneven verge like asphalt if it offers the same footprint. A raised
        landing has to continue to the outside of the scan, so a median
        separating two lower lanes cannot count as a shoulder.
        """
        r,w=self.road,self.world
        if (self.kerb_release or self.parking or getattr(s,'air',True) or not .14<s.speed
                or s.planar>=9 or abs(s.fz)>.06 or abs(e)>2.5 or self.end-i<45
                or self.ramp>=i or self.crests or self.transient or self.shallow
                or not hasattr(r,'opposing') or r.junction[i]<32
                or any(a[i]<32 for a in r.split.values())
                or not 0<=s.seq-self.ready<=6 or not 0<=s.seq-w.seq<=4
                or not 0<=s.t-w.stamp<.16):
            return
        p=complex(s.x,s.y)
        if (any(abs(q-p)<18 for q,_,_ in self.hits.values()) or
                any(abs(a.pos-p)<24 for a in w.tracks.values())):
            return
        for side in (-1,1):
            if (w.gaps[side]<2 or side not in r.opposing or
                    any(i-12<=j<=i+24 for j in r.opposing[side])):
                continue
            rows=[]
            for j,spans,age in bands:
                if j-i>10 or age>.36 or r.ids[j]!=r.ids[i]:
                    break
                lo,hi,z=spans[0]
                edge=lo if side<0 else hi
                cells=self.rows[j].ground
                pitch=14.4/len(cells)
                if (pitch>.8 or not 1.6<=side*edge<=3.2 or
                        not lo<=min(-1.6,e) or not hi>=max(1.6,e)
                        or abs(z-r.deck[j])>.09):
                    break
                k=round((edge+6.4)/pitch)
                h=cells[k][0]
                outside=cells[k+1:] if side>0 else cells[:k][::-1]
                # One low step onto a broad landing, or shallow rough
                # ground. No second lip, sharp drop, wall or missing ray.
                lip=outside[0][0]-h
                raised=.10<lip<=(.21 if s.planar<6 else .16)
                if (abs(h-r.deck[j])>.09 or (len(outside)-1)*pitch<2.39 or
                        (not raised and not -.08<=lip<=.10)
                        or any(abs(m)>.24 or abs(a-h-lip)>.09 or
                               (raised and a-h<.085) for a,m in outside)
                        or any(abs(a-b)>min(.095,.24*pitch)
                               for (a,_),(b,_) in zip(outside,outside[1:]))):
                    break
                if rows:
                    last,prior,step,_=rows[-1]
                    if j-last>4 or abs(edge-prior)>.41 or abs(lip-step)>.045:
                        break
                rows.append((j,edge,lip,spans))
            if len(rows)<2 or rows[0][0]-i>2 or rows[-1][0]-i<5:
                continue
            # Leave the outermost sample unused. Keep the ordinary deck
            # height, later sections, obstacle checks and actor sweeps.
            for j,edge,_,spans in rows:
                lo,hi,z=spans[0]
                extent=round(min(5.6,abs(edge)+2.4),2)
                spans[0]=(-extent,hi,z) if side<0 else (lo,extent,z)

    def sections(self,s,i,e,*,branches=False):
        horizon=268 if self.flat_out else 151 if self.sprint else 90
        limit=self.visible(s) if self.sprint else 90.
        self.rows={k:r for k,r in self.rows.items() if i-14<=k<=i+horizon and 0<=s.t-r.stamp<2.5}
        self.check_grade_breaks(i,s.t)
        bands=[]
        last,z=i,s.z-.42
        for j,row in sorted(self.rows.items()):
            if j<=i or s.t-row.stamp>.72:
                continue
            if j-i>limit:
                break
            if self.sprint and j-i>86 and s.t-row.stamp>.4:
                # Old interleaved rows must not truncate a complete new
                # survey. Skip the stale sample, still enforce maximum
                # spacing from the previous accepted row below.
                continue
            step=j-last
            if step>max(6,min(13,5+.23*(last-i))):
                break
            r=self.road
            bias=None
            if (j-i<=12 and abs(e)<=1 and hasattr(r,'deck') and hasattr(r,'ids')
                    and r.ids[i]==r.ids[j]):
                bias=s.z-.42-r.deck[i]
            intervals=row.intervals(z,.34+.30*step,e,r.deck[j] if hasattr(r,"deck") else None,
                                    occupied_bias=bias)
            if hasattr(self.road, 'deck'):
                intervals=[span for span in intervals if abs(span[2]-self.road.deck[j])<1.25]
            if not intervals:
                break
            lo,hi,z=intervals[0]
            if self.sprint and limit>86 and j-i>=58:
                w=self.world
                x=((self.road.p[j]-w.origin)/w.forward).real
                # Preserve established short rows; never grant extra room
                # past a measured grade that diverges from the beam plane.
                pitch=w.pitch if self.measured_pitch is None else self.measured_pitch
                if abs(z+.42-w.altitude-x*pitch)>.42:
                    if j-i>86:
                        break
                    limit=86.
            if branches or self.full_send_car:
                bands.append((j,intervals,s.t-row.stamp))
            else:
                bands.append((j,lo,hi,z,s.t-row.stamp))
            last=j
        self.kerb_release=False
        if self.full_send_car:
            self.occupied_kerb(s,i,e,bands)
            if self.flat_out:
                self.wide_surface(s,i,e,bands)
            self.shoulder(s,i,e,bands)
            if not branches:
                return [(j,*spans[0],age) for j,spans,age in bands]
        return bands
