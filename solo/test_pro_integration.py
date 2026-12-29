"""Production decisions at the boundary between planning and vehicle control."""
from dataclasses import replace
from unittest import TestCase

from lattice import Curve, Option
from pilot import Pilot, swept_lead
from style import Profile
from test_full_send import setup


class RollingPass(TestCase):
    def test_yielding_between_power_requests_is_not_immobilization(self):
        from test_genes import driver, vehicle
        p=driver()
        first=replace(vehicle(),vx=0.,dt=.04)
        def frame(n,limit):
            s=replace(first,seq=first.seq+n,t=first.t+.04*n)
            p.planner.best.reason='body'
            p.planner.best.limit=limit
            p.c.world.stamp=s.t
            return p.control(s,first,())
        self.assertGreater(frame(0,3.)[1],.5)
        for n in range(1,24):
            self.assertFalse(frame(n,0.)[1])
        self.assertGreater(frame(24,3.)[1],.5)
        self.assertEqual(p.why,'body')
        # A genuine sustained power request with no response still trips.
        for n in range(25,46):
            frame(n,3.)
        self.assertEqual(p.why,'stuck')

    def test_uncertified_straight_rays_cannot_open_opposing_lane(self):
        for defect in ('rise','bend','junction'):
            p,s=setup()
            r=p.c.road
            r.opposing[-1]=r.opposing[1]
            if defect=='rise': r.deck[48]=3.
            if defect=='bend': r.k[24]=.04
            if defect=='junction': r.junction[0]=40
            o=p.plan(s,0,0.,0.,0.)
            self.assertFalse(p.outbound)
            self.assertLessEqual(abs(o.curve.goal),2.8,defect)

    def test_closing_distance_before_diverging_exit(self):
        p,s=setup(speed=10)
        r=p.c.road
        r.opposing={}
        r.split={1:[56]*len(r.p)}
        o=Option(Curve(0,0,0,3.65,18,2.7),31,10,-22,'range',0,9)
        self.assertFalse(p.rolling_space(s,0,o,20,6))
        self.assertTrue(p.rolling_space(s,0,o,12,0))

    def test_tuck_does_not_hide_split_or_authorize_unseen_return(self):
        for sign in (-1,1):
            p,s=setup(speed=8)
            p.c.road.split={sign:[12]*len(p.c.road.p)}
            w=p.c.world
            w.tracks.clear()
            w.observed.clear()
            w.gaps[-sign]=5
            s=replace(s,y=sign*3.9)
            p.resume_pass=(frozenset(['car']),sign,s.t+.45)
            pick=p.plan(s,0,s.y,0.,0.)
            self.assertTrue(p.resume_pass)
            self.assertGreater(pick.curve.goal*sign,2.6)
            self.assertEqual(pick.limit,0.)

    def test_fresh_traffic_reacquired_before_merging(self):
        for sign in (-1,1):
            p,s=setup(speed=9)
            s=replace(s,y=sign*3.9)
            p.c.road.opposing={}
            pilot=Profile(37,False,False,False).apply(Pilot(p.c.road,p.c.end,37))
            pilot.c,pilot.planner,pilot.last=p.c,p,s
            p.waiting={'car':0}
            p.best=Option(Curve(0,s.y,0,sign*3.65,15,0),65,20,-80,'range',0,12)
            car=replace(p.c.world.tracks['car'],pos=-5.63+0j,velocity=6+0j)
            p.reservations['car']=car
            frame=replace(s,t=s.t+.123,seq=s.seq+1)
            pilot.invalidate(frame)
            pilot.invalidate(replace(frame,t=frame.t+.09))
            plan=pilot.planner
            self.assertFalse(plan.waiting)
            self.assertIsNone(plan.best)
            self.assertEqual(pilot.steer,0.)
            t=frame.t+.15
            c=pilot.c
            c.rows={k:replace(row,stamp=t) for k,row in p.c.rows.items()}
            w=c.world
            w.seq,w.stamp,w.observed=20,t,{'car'}
            for dt,x in ((0.,-5.63),(.12,-6.39),(.24,-9.)):
                w.stamp=t+dt
                w.tracks={'car':replace(car,stamp=t+dt,pos=x+0j)}
                pick=plan.plan(replace(frame,t=t+dt,seq=20),0,s.y,0.,0.)
                if x>-8:
                    self.assertIn('car',plan.waiting)
                    self.assertGreaterEqual(sign*pick.curve.goal,2.6)
                else:
                    self.assertIn('car',plan.passed)
                    self.assertFalse(plan.waiting)
                    self.assertEqual(plan.flank_side,0)

    def test_turning_away_before_hitch_does_not_reserve_a_split_forever(self):
        # ret84hill. The lead departed, the observer reset, and a split
        # forced indefinite braking while waiting to see the old ID again.
        for x,count,clear in ((20,3,True),(38,3,False),(59,8,False),(20,2,False)):
            p,s=setup(speed=8)
            pilot=Profile(37,False,False,False).apply(Pilot(p.c.road,p.c.end,37))
            pilot.c,pilot.planner,pilot.last,pilot.i=p.c,p,replace(s,x=40,y=2.8),40
            p.waiting={'car':14}
            p.reservations={'car':replace(p.c.world.tracks['car'],pos=x-3j,stamp=.1)}
            p.c.world.tracks.clear()
            p.c.world.observed.clear()
            p.best=Option(Curve(40,2.8,0,2.65,13,2),25,10,-30,'body',0,10)
            pilot.invalidate(replace(s,t=1.13,seq=14))
            w=pilot.c.world
            w.gaps[-1]=count
            w.observed=set()
            w.stamp=1.5
            pilot.planner.recheck_flank(replace(s,t=1.5),42,2.7)
            self.assertEqual(pilot.planner.resume_pass is None,clear)
            self.assertIsNone(pilot.planner.best)
            self.assertFalse(pilot.planner.passed)

    def test_straight_limit_requires_a_real_bypass(self):
        p,s=setup(speed=15)
        p.waiting={'car':0}
        a=replace(p.c.world.tracks['car'],pos=30.,velocity=5.)
        def check(car):
            return swept_lead(s,p,Curve(0,0,0,3.65,17,2),'car',car,0,55,0j,1)
        self.assertTrue(check(a))
        for changes in (dict(pos=9.),dict(police=True),dict(pedestrian=True),
                        dict(velocity=5+2j),dict(turn_rate=.2),dict(stamp=s.t-.2)):
            self.assertFalse(check(replace(a,**changes)))
        p.c.world.observed.clear()
        self.assertFalse(check(a))

    def test_cut_in_commits_instead_of_resetting_steering_delay(self):
        from challenges import make
        from rollout import run
        from sector import Sectors
        for name in ('cut_in','moving_gap'):
            result=run(make(7120503,name,3),'full',sectors=Sectors(),hoon=True)
            self.assertTrue(result['arrived'],result)
            self.assertFalse(result['collision'])
            self.assertEqual(result['sectors']['moving_passes'],1)


class CosmeticImpact(TestCase):
    def test_small_separate_losses_never_waive_a_later_impact(self):
        from engine import Trip
        from test_solo import sample
        for mode in (22,29,37):
            ride=Trip(None,Profile(mode,False,True,True),None,None,None,None)
            s=replace(sample(),vx=12,hp=88.)
            for n in range(1,7):
                a=replace(s,seq=s.seq+n,t=s.t+n*.04,hp=s.hp-.3*n)
                self.assertEqual(ride.mobile_after_damage(a,s),mode>22)
            self.assertFalse(ride.mobile_after_damage(
                replace(a,t=a.t+.04,seq=a.seq+1,hp=a.hp-2,vx=6),s))
