"""Counterexamples from the private grade and mid-turn hitch replay."""
from dataclasses import replace
import math
import unittest

import test_horizon


class Momentum(unittest.TestCase):
    def test_grade_does_not_command_braking_on_supported_sprint(self):
        h=test_horizon.Horizon()
        for speed,bike in [(37,False),(37,True),(22,False),(29,False)]:
            s,p,_=h.sample(speed=speed,bike=bike,velocity=20)
            p.c.ramp=16
            option=h.check(s,p)
            if speed==37 and not bike:
                self.assertGreater(option.limit,20)
            else:
                self.assertEqual(option.limit,10.5)

    def test_apex_uses_velocity_only_when_it_is_coming_back(self):
        s,p,_=test_horizon.Horizon().sample(speed=37,bike=False,velocity=7)
        for side in (-1,1):
            p.c.road.k[0]=side*.09
            def tangent(angle):
                sample=replace(s,vx=7*math.cos(angle),vy=7*math.sin(angle))
                return [c for c in p.planner.targets(0,.3,-side*.32,sample,side*.7)
                        if c.goal==0 and abs(c.slope-math.tan(angle))<1e-6]
            self.assertEqual(len(tangent(-side*.22)),3)
            self.assertFalse(tangent(-side*.42))
            p.planner.race=False
            self.assertFalse(tangent(-side*.22))
            p.planner.race=True

    def test_countersteer_both_ways_only_while_rotation_is_building(self):
        from pilot import flat_steer
        for side in (-1,1):
            self.assertEqual(flat_steer(side*.8,side*.12,-side*1.2),side*.8)
            self.assertEqual(flat_steer(side*.8,-side*.03,-side*1.2),side*.8)
            self.assertLess(side*flat_steer(side*.8,-side*.26,-side*1.2),0)

    def test_old_ground_or_a_static_hit_veto_blind_coasting(self):
        for stale,hit in ((True,False),(False,True)):
            h=test_horizon.Horizon()
            s,p,_=h.sample(speed=37,bike=False,velocity=24)
            p.last=replace(s,gear=4)
            p.planner.best=replace(h.check(s,p),age=.34 if stale else 0.)
            if hit:
                p.c.hits[1]=(30+0j,s.t,s.z)
            frame=replace(p.last,t=s.t+.14,seq=s.seq+1)
            p.invalidate(frame)
            self.assertGreater(p.resense(frame,0,0)[2],0)

    def test_short_hitch_can_only_coast_and_cannot_renew_itself(self):
        h=test_horizon.Horizon()
        s,p,_=h.sample(speed=37,bike=False,velocity=18)
        p.last=replace(s,gear=3)
        p.planner.best=h.check(s,p)
        p.steer=.5
        frame=replace(p.last,t=s.t+.11,seq=s.seq+1)
        p.invalidate(frame)
        self.assertIsNone(p.planner.best)
        self.assertEqual(p.steer,0.)
        self.assertEqual(p.resense(frame,0,0),(0,0,0,0,'resense'))
        self.assertGreater(p.resense(frame,0,.11)[2],0)
        self.assertGreater(p.resense(replace(frame,t=s.t+.26),0,0)[2],0)
        p.invalidate(frame)
        self.assertGreater(p.resense(frame,0,0)[2],0)
