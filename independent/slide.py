"""Optional rotation on a verified bend, with a separate grip recovery.

The Hoon quarter turn has its own bounded accelerator and handbrake
pulse. Other cars only use a short unpowered pulse on verified arcs.
"""
from corridor import stopping
from cmath import phase
from powerslide import Sequence, QUARTER, quarter_side, fit_turn


def open_bend(p,s,gap):
    if p.why=='range':
        return True
    # A complete path to a distant pin can have just as much usable road
    # as a truncated view. Reserve 30 m of measured slide and recovery
    # support, then the ordinary full delayed stopping envelope. Never
    # start on a strategic hold, offset terminal or intermediate route.
    road=p.road
    if (p.why!='goal' or p.end!=road.end or gap<62 or
            getattr(road,'stop_bound',None) is not None or
            getattr(road,'kerb_bound',None) is not None or
            abs(road.goal-complex(s.x,s.y))<40):
        return False
    planner=p.planner
    return gap>=30+stopping(s.planar,0,planner.lag,planner.brake,planner.power)


class Slide:
    def __init__(self):
        self.power_seq=None
        self.arc_time=None
        self.carry=0.
        self.turn=None
        self.began=self.released=None
        self.last=None
        self.side=0
        self.exit=None
        self.straight=None

    def recovered(self,p,s,slip,heading,error):
        # Measure recovery only after a normal timed release. An aborted
        # pulse, damage, or a telemetry reset cannot re-arm this road.
        if not self.exit or p.profile.cruise!=37:
            return False
        station,health=self.exit
        if s.hp<health or s.air or p.planner.retries or s.dt>=.085:
            self.exit=None
            return False
        if (s.t-self.released<2 or p.i-station<40 or s.speed<9 or s.gear<1
                or abs(slip)>.035 or abs(p.yaw)>.08 or abs(heading)>.055
                or abs(error)>.4 or p.hold_station is not None
                or p.planner.waiting or p.planner.threats or p.c.world.tracks
                or p.c.transient or p.c.hits or p.c.crests
                or not 0<=s.t-p.c.world.stamp<=.15
                or max(map(abs,p.road.k[p.i:p.i+8]))>.004):
            self.straight=None
            return False
        if self.straight is None or s.seq!=self.straight[1]+1:
            self.straight=(s.t,s.seq)
        since=self.straight[0]
        self.straight=(since,s.seq)
        return s.t-since>=.65

    @staticmethod
    def clear(p,s,slip,heading,error,feed,gap):
        i,c,road=p.i,p.c,p.road
        w,opt=c.world,p.planner.best
        if (not p.profile.hoon or p.profile.cruise not in (29,37) or p.profile.bike or
                not p.profile.slide or not p.profile.cinematic or s.mass!=1800 or s.air or s.gear<1 or
                not 0<s.hp<=100 or not 0<s.dt<=.055 or abs(s.fz)>.035 or abs(s.vz)>1 or
                p.end-i<62 or p.hold_station is not None or
                abs(opt.curve.goal)>1.65 or gap<40 or opt.width<8 or not open_bend(p,s,gap) or
                abs(opt.curve.offset(i)+error)>1.6 or abs(p.steer)<.42 or
                p.planner.waiting or p.planner.threats or p.planner.swaps or
                p.planner.retries or c.transient or c.hits or w.tracks or
                c.crests or c.ramp>=i or c.parking or
                not 0<=s.t-p.plan_time<.18 or not 0<=s.t-w.stamp<.16 or
                not 0<=s.seq-w.seq<=4 or min(w.gaps.values())<2 or
                not hasattr(road,'deck') or not hasattr(road,'junction') or
                not hasattr(road,'split') or road.junction[i]<55 or
                any(x[i]<55 for x in road.split.values()) or
                abs(slip)>.11 or abs(heading)>.12 or abs(error)>.55 or
                not 11<s.speed<=16 or not .018<=abs(feed)<=.043 or
                not .14<=abs(p.yaw)<=.62 or p.yaw*feed<=0 or p.steer*feed>=0):
            return False
        side=1 if feed>0 else -1
        # A single sustained turn. Avoid switching direction in recovery.
        if (min(side*x for x in road.k[i:i+10])<.014 or
                any(not -.002<=side*x<=.043 for x in road.k[i:i+30])):
            return False
        # Prove bilateral support for extra displacement, not just total
        # width on a potentially one-sided strip. Use actual measured rows.
        last=i
        level=True
        # A 2% grade moves the pavement 60 cm over the recovery
        # distance. Only Full Send may prove the entire bend against a
        # continuous, pitch-matched deck instead of a horizontal plane.
        graded=(p.profile.cruise==37 and abs(s.z-.42-road.deck[i])<.10)
        for j,row in sorted(c.rows.items()):
            if j<=i or not 0<=s.t-row.stamp<=.52:
                continue
            if j-last>min(8,5+(last-i)//6):
                return False
            y=opt.curve.offset(j)
            def supported(expected,tolerance):
                return any(lo<=min(-4,y-3) and hi>=max(4,y+3) and
                           abs(z-road.deck[j])<.6 for lo,hi,z in
                           row.intervals(expected,tolerance,0.,road.deck[j]))
            level=level and supported(s.z-.42,.45)
            if graded:
                slopes=(road.deck[m]-road.deck[m-1] for m in range(last+1,j+1))
                graded=(all(abs(g)<=.035 and abs(g-s.fz)<.015 for g in slopes) and
                        supported(road.deck[j],.10))
            if not (level or graded):
                return False
            if j-i>=30:
                return True
            last=j
        return False

    def powered(self,p,s,slip,heading,error,gap,pedals):
        # The measured Hoon line is about 29 m long. Revalidate the
        # current sweep every frame, including during the powered exit.
        active=self.turn is not None
        self.power_seq=None
        if not active and (not p.profile.hoon or self.began is not None or not 12<=s.speed<=14
                or abs(heading)>.055 or abs(error)>.3 or abs(slip)>.04
                or abs(p.yaw)>.13 or gap<60 or pedals[0]<.28 or not open_bend(p,s,gap)):
            return
        i,r=p.i,p.road
        if not active:
            if not hasattr(r,'f') or i+60>p.end:
                return
            side=quarter_side(r,i,s)
            if not side:
                return
        c,planner=p.c,p.planner
        opt,w=planner.best,c.world
        ok=(p.profile.hoon and p.profile.cruise in (29,37) and p.profile.slide
            and p.profile.cinematic and not p.profile.bike and s.mass==1800
            and not s.assist and not s.air and s.gear>=1 and s.hp>22
            and not pedals[1] and not pedals[2] and s.brake<=.05
            and 0<s.dt<=.055 and 8<s.planar<16 and abs(s.fz)<.035 and abs(s.vz)<1
            and abs(error)<1.25 and abs(heading)<.52 and abs(slip)<.46
            and p.hold_station is None and p.end-i>=42 and p.why in ('range','goal')
            and opt.width>=9 and abs(opt.curve.goal)<.5 and not opt.curve.rejoin
            and not planner.waiting and not planner.threats and not planner.swaps
            and not planner.retries and not c.transient and not c.hits and not w.tracks
            and not c.crests and c.ramp<i and not c.parking and min(w.gaps.values())>=2
            and 0<=s.t-p.plan_time<.18 and 0<=s.t-w.stamp<.15 and 0<=s.seq-w.seq<=4
            and gap>10+stopping(s.planar,.085,planner.lag,planner.brake,12)
            and hasattr(r,'deck') and hasattr(r,'junction') and hasattr(r,'split')
            and r.junction[i]>=42 and all(a[i]>=42 for a in r.split.values()))
        if ok:
            last=i
            for j,row in sorted(c.rows.items()):
                if j<=i or not 0<=s.t-row.stamp<=.52:
                    continue
                if (j-last>min(8,5+(last-i)//6) or j>r.end or
                        abs(r.deck[j]-r.deck[last])>.035*(j-last) or not any(
                            lo<=-4.5 and hi>=4.5 and abs(h-r.deck[j])<.25
                            for lo,hi,h in row.intervals(r.deck[j],.15,0.,r.deck[j]))):
                    break
                last=j
                if last-i>=32:
                    break
            ok=last-i>=32
        if not active:
            if not ok:
                return
            angle=phase(r.f[i+29]/complex(s.fx,s.fy))
            self.turn=Sequence(fit_turn(QUARTER,s.planar,angle),s,side)
            self.began=s.t
        else:
            last=self.turn.last
            ok=ok and last.seq+1==s.seq and 0<s.t-last.t<=.055 and (
                last.epoch,last.car,last.gx,last.gy,last.gz)==(s.epoch,s.car,s.gx,s.gy,s.gz)
        if ok:
            stick,gas,brake,hand=self.turn.step(s,0)
            if not self.turn.abort and not self.turn.done:
                if hand:
                    self.power_seq=s.seq
                p.steer=stick
                return (gas,brake,hand),True
        if self.turn.done and not self.turn.abort:
            # The program has already completed traction recovery. Avoid
            # the legacy power cut after an unpowered handbrake pulse.
            self.exit=(p.i,s.hp)
            self.released=s.t-.8
        else:
            self.released=s.t
        self.turn=None
        return pedals,False

    @staticmethod
    def swept_clear(p,s):
        """Verify the next 30 m of a selected line, including rear swing."""
        r,c,i=p.road,p.c,p.i
        # A retained static return well outside this bend still belongs
        # to the collision planner. Cover the full 5 m half-width using
        # discs at six-metre stations plus half a step for interpolation.
        if c.hits:
            centres=r.p[max(0,i-3):i+34:6]
            if any(any(abs(point-origin)<8.5 for origin in centres)
                   for point,_,_ in c.hits.values()):
                return False
        last=i
        for j,row in sorted(c.rows.items()):
            if j<=i or not 0<=s.t-row.stamp<=.52:
                continue
            if (j-last>min(6,4+(last-i)//6) or j>r.end or
                    abs(r.deck[j]-r.deck[last])>.035*(j-last) or
                    not any(lo<=-5 and hi>=5 and abs(h-r.deck[j])<.24
                            for lo,hi,h in row.intervals(r.deck[j],.24,0.,r.deck[j]))):
                return False
            if j-i>=30:
                return True
            last=j
        return False

    def arc(self,p,s,slip,heading,error,feed,gap,pedals):
        """A short turn-in on a wide, unoccupied, already selected arc.

        Ordinary cars use only a single unpowered pulse. The tracker
        owns the exit line, its brake and all subsequent power requests.
        """
        active=self.arc_time is not None
        street=p.profile.hoon and s.assist==6 and s.mass==1800
        if not active and (self.began is not None or p.profile.cruise!=37 or
                not p.profile.slide or not p.profile.cinematic or p.profile.bike or
                not (9.5 if street else 11.4)<=s.speed<=16 or abs(slip)>.055 or abs(error)>.28 or
                abs(heading)>.12 or not .018<=abs(feed)<=(.075 if street else .057) or
                not .18<=abs(p.yaw)<=(.78 if street else .65) or feed*p.yaw<=0 or
                abs(p.steer)<.47 or p.steer*feed>=0 or gap<62):
            return
        i,r,c,plan=p.i,p.road,p.c,p.planner
        w,opt=c.world,plan.best
        gas,brake,hand=pedals
        if not active:
            if (not hasattr(r,'junction') or not hasattr(r,'p') or
                    i<3 or i+62>p.end or not open_bend(p,s,gap)):
                return
            # A connector already occupied for three metres, or a plain
            # open curve. Never initiate on the approach to a fork.
            inside=r.junction[i]==0 and r.junction[i-3]==0
            if not inside and (r.junction[i]<55 or p.profile.hoon):
                return
            side=1 if feed>0 else -1
            ks=r.k[i:i+30]
            angle=side*sum(ks)
            if (not (.95 if street else .43)<=angle<=1.65 or min(side*k for k in ks[:6])<.012 or
                    any(not -.003<=side*k<=(.078 if street else .058) for k in ks)):
                return
        else:
            side=self.side
        prior=self.last
        ok=(not brake and not hand and 0<=s.brake<=.05 and s.hp>55 and not s.air and
            1000<=s.mass<=2450 and s.gear>=1 and 0<s.dt<=.055 and abs(s.vz)<=1 and
            abs(s.fz)<.035 and (8 if street else 10)<s.planar<=16.2 and abs(slip)<.16 and
            abs(heading)<.20 and abs(error)<.55 and p.hold_station is None and
            p.end-i>=50 and p.why in ('range','goal') and opt.width>=10 and
            abs(opt.curve.goal)<=1.65 and abs(opt.curve.offset(i)+error)<=1.65 and
            not opt.curve.rejoin and not plan.waiting and not plan.threats and
            not plan.swaps and not plan.retries and not c.transient and not w.tracks and
            not c.crests and c.ramp<i and not c.parking and min(w.gaps.values())>=2 and
            0<=s.t-p.plan_time<.18 and 0<=s.t-w.stamp<.16 and 0<=s.seq-w.seq<=4 and
            gap>=max(45,10+stopping(s.planar,.085,plan.lag,plan.brake,12)) and
            hasattr(r,'deck') and hasattr(r,'split') and all(a[i]>=45 for a in r.split.values()) and
            all(j==0 or j>=30 for j in r.junction[i:i+12]) and
            (prior is None or (prior.seq+1==s.seq and 0<s.t-prior.t<=.055 and
             s.hp>=prior.hp and (s.car,s.epoch,s.assist)==(prior.car,prior.epoch,prior.assist))) and
            self.swept_clear(p,s))
        if not active:
            if not ok:
                return
            self.began=s.t
            self.side=side
            self.arc_time=min(.32 if p.profile.hoon else .24,.17+.16*angle)
        self.last=s
        if not ok:
            self.arc_time=None
            self.released=s.t
            return pedals,False
        if self.released is None:
            if (s.t-self.began<self.arc_time and side*feed>.01 and
                    side*p.yaw<.85 and side*slip<.105 and side*heading<.14 and
                    p.steer*side<0):
                # Build rotation before the apex and release promptly
                # against measured yaw, slip and the road tangent.
                target=min(.79,.68+2*abs(feed))
                p.steer=-side*min(target,abs(p.steer)+.09)
                return (0,0,1),True
            self.released=s.t
            if street:
                self.carry=max(0.,min(1.,(.35-side*slip)/.07))
        elapsed=s.t-self.released
        if elapsed<.8:
            if street and self.carry:
                from performance import catch_power
                remaining=side*(sum(r.k[i:i+30])-heading)
                power=catch_power(self.carry,side*p.steer,remaining,side*p.yaw,side*slip)
                if power and gas and elapsed>=.07:
                    return (min(gas,power),0,0),False
                if elapsed>=.07:
                    self.carry=0.
            # The regular steering controller is already tracking the
            # exit. Wait for wheel release before restoring its pedal.
            grip=max(0.,min(1.,(elapsed-.07)/.35,1.-8*max(0.,abs(slip)-.04)))
            return (gas*grip,0,0),False
        self.arc_time=None
        self.exit=(p.i,s.hp)
        return pedals,False

    def command(self,p,s,slip,heading,error,feed,gap,pedals):
        result=self.powered(p,s,slip,heading,error,gap,pedals)
        if result is not None:
            return result
        result=self.arc(p,s,slip,heading,error,feed,gap,pedals)
        if result is not None:
            return result
        gas,brake,hand=pedals
        if self.released is None:
            intact=self.last is None or (s.seq==self.last.seq+1 and
                    0<s.t-self.last.t<=.055 and s.hp>=self.last.hp and
                    (s.car,s.epoch)==(self.last.car,self.last.epoch))
            self.last=s
            ok=(intact and not brake and not hand and 0<=s.brake<=.05 and 0<=s.gas<=1 and
                self.clear(p,s,slip,heading,error,feed,gap))
            if self.began is None:
                if not ok or abs(slip)>.055 or abs(error)>.28:
                    return pedals,False
                # On tighter arcs the speed envelope can drop below
                # 13 m/s before the grip controller finishes braking.
                # Only join an established turn on a clean pickup.
                if s.speed<13 and not (
                        p.profile.cruise==37 and s.hp>22 and s.speed>=12 and
                        p.planner.best.width>=9 and gap>=65 and
                        .025<=abs(feed)<=.043 and .30<=abs(p.yaw)<=.58 and
                        abs(error)<.18 and abs(heading)<.07 and gas>.22):
                    return pedals,False
                if p.why=='goal':
                    # A pulse can travel up to 6 m before release. Do not
                    # arm on the very last metres of an otherwise valid bend.
                    side=1 if feed>0 else -1
                    if gap<68 or min(side*k for k in p.road.k[p.i:p.i+16])<.014:
                        return pedals,False
                self.began=s.t
                self.side=1 if feed>0 else -1
            # Guided I02 included 0.36–0.39 s button holds with both
            # triggers released at onset. Use a shorter command window in
            # the slower drift-course regime and release on measured slip.
            duration=.32 if p.profile.cruise==37 else .18
            if ok and feed*self.side>0 and s.t-self.began<duration:
                return (0,0,1),True
            self.released=s.t
            if ok and feed*self.side>0 and s.t-self.began>=duration:
                self.exit=(p.i,s.hp)
        if self.exit and self.recovered(p,s,slip,heading,error):
            # Arm for a later distinct bend. An ordinary steering frame
            # separates recovery from every possible initiation.
            self.began=self.released=self.exit=self.straight=None
            self.last=s
            return pedals,False
        # Ramp back to the requested power
        # over regrip. Never alter the service brake or ordinary stop.
        t=s.t-self.released
        if 0<=t<.8 and gas and not brake and not hand:
            return (gas*max(0.,min(1.,(t-.14)/.66,1.-6*abs(slip))),0,0),False
        return pedals,False
