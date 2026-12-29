"""Fresh, measured distance in the first post-hitch decision."""
from dataclasses import replace
from unittest import TestCase

import test_horizon
from pilot import straight_brake
from style import Profile
from sensors import Body


class RollingSight(TestCase):
    def setup(self,velocity=31):
        h=test_horizon.Horizon()
        s,p,_=h.sample(speed=37,bike=False,velocity=velocity)
        Profile.parse('37','0','hoon','1').apply(p)
        p.last=replace(s,gear=4)
        p.planner.best=h.check(s,p)
        frame=replace(p.last,t=s.t+.12,seq=s.seq+1)
        p.invalidate(frame)
        p.c.request_survey(frame,0)
        return h,frame,p,p.c.sensor

    def test_first_fresh_decision_has_stopping_distance(self):
        for obstruction in (False,True):
            h,s,p,sensor=self.setup()
            self.assertEqual(len(sensor.pending),109)
            self.assertLess(sensor.pending[2],0)
            self.assertEqual(sensor.pending[2],sensor.pending[-1])
            self.assertEqual(sensor.pending[-6],164)
            self.assertFalse(p.c.accept(s,sensor.road))
            self.assertIsNone(p.planner.best)
            if obstruction:
                sensor.bodies.append(Body(2,98+0j,1+0j,.42))
            for n in (1,2,3):
                now=replace(s,seq=s.seq+n,t=s.t+.035*n)
                scan=sensor.observe(now)
                if n<3:
                    self.assertFalse(p.c.accept(now,sensor.road))
            self.assertEqual(scan[0],now.seq)
            self.assertTrue(p.c.accept(now,sensor.road))
            p.c.world.refresh(now,sensor.world)
            p.c.rays(now,0,scan)
            result=h.check(now,p)
            if obstruction:
                self.assertLess(result.room,98)
                self.assertLess(result.limit,s.planar)
            else:
                self.assertGreater(result.room,150)
                self.assertGreater(result.limit,s.planar)
                self.assertLessEqual(p.c.visible(replace(now,t=now.t+.16)),86)

    def test_short_horizon_at_low_speed(self):
        _,s,p,sensor=self.setup(9)
        self.assertEqual(len(sensor.pending),79)
        self.assertEqual(sensor.pending[-6],86)

    def test_trip_brake_prior_requires_the_measured_regime(self):
        _,s,p,_=self.setup()
        def b(sample=s,slip=0,yaw=0,bound=7.1):
            return straight_brake(sample,p.road,0,slip,yaw,bound)
        self.assertTrue(6.8<b()<7.1)
        self.assertEqual(b(bound=4.4),4.4)
        for changed in (dict(mass=1400.),dict(air=1),dict(fz=-.10),dict(hp=38.)):
            self.assertEqual(b(replace(s,**changed)),6.)
        self.assertEqual(b(slip=.08),6.)
        self.assertEqual(b(yaw=.25),6.)
        p.road.k[53]=.018
        self.assertEqual(b(),6.)
        p.road.k[53]=0
        p.road.deck[30]=.2
        self.assertEqual(b(),6.)

    def test_pressure_ramp_cannot_poison_the_rest_of_a_journey(self):
        _,s,p,_=self.setup()
        def sample(t,v,demand=1.):
            p.service_response(replace(s,t=t,vx=v,brake=demand,dt=.04))
        for t,v in ((0.,28.9),(.05,28.7),(.10,28.4),(.15,27.7),(.20,27.0)):
            sample(t,v)
            self.assertEqual(p.brake_bound,7.1)
        sample(.25,26.4,0.)
        for i in range(6):
            sample(.30+i*.04,26.-.20*i)
        self.assertAlmostEqual(p.brake_bound,5.)
        p.invalidate(s)
        self.assertIsNone(p.brake_sample)
        self.assertAlmostEqual(p.brake_bound,5.)
