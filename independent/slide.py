"""Optional Hoon rotation on a verified bend, with a separate grip recovery.

No road extrapolation or raised speed cap. Handbrake and pedals are mutually
exclusive. Steering continues to follow the production slip-aware controller.
"""
from corridor import stopping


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

    def command(self,p,s,slip,heading,error,feed,gap,pedals):
        gas,brake,hand=pedals
        if self.released is None:
            intact=self.last is None or (s.seq==self.last.seq+1 and
                    0<s.t-self.last.t<=.055 and s.hp>=self.last.hp and
                    (s.car,s.epoch)==(self.last.car,self.last.epoch))
            self.last=s
            ok=(intact and not brake and not hand and 0<=s.brake<=.05 and 0<=s.gas<=1 and
                self.clear(p,s,slip,heading,error,feed,gap))
            if self.began is None:
                if not ok or abs(slip)>.055 or s.speed<13 or abs(error)>.28:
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
