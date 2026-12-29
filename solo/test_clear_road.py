"""Exercise the discretionary pass budget with production sweeps."""
import unittest
from unittest.mock import patch

import test_horizon
from traffic import Actor


class ClearRoad(unittest.TestCase):
    def sample(self,**options):
        args=dict(speed=37,bike=False,velocity=22)
        args.update(options)
        s,p,_=test_horizon.Horizon().sample(**args)
        # Force the short sensor envelope below cruise. The existing
        # full-speed early exit must not account for the savings.
        p.c.axial_clear=False
        return s,p

    def sweep(self,s,p):
        with patch.object(p.planner,'assess',wraps=p.planner.assess) as assess:
            best=p.planner.plan(s,0,0.,0.,0.)
        return best,[c.args[3].goal for c in assess.call_args_list]

    def test_clear_through_sweep_retains_identical_stopping_and_tracking(self):
        s,p=self.sample()
        with patch.object(p.planner,'clear_straight',return_value=False):
            reference,all_goals=self.sweep(s,p)
        best,goals=self.sweep(*self.sample())
        self.assertEqual(best,reference)
        self.assertLess(best.limit,37)
        self.assertEqual(goals,[0.,-1.6,-1.6,1.6,1.6])
        self.assertEqual(len(all_goals)-len(goals),6)

    def test_keep_wide_options_for_traffic_obstructions_and_uncertainty(self):
        for case in ('actor','post','stale','short','fork','split','bend','sweeper'):
            with self.subTest(case=case):
                s,p=self.sample()
                w=p.c.world
                if case=='actor':
                    w.tracks['lead']=Actor(35+0j,10,1,s.z,False,s.t,.1)
                    w.observed.add('lead')
                elif case=='post':
                    p.c.hits[1]=(28+0j,s.t,s.z)
                elif case=='stale':
                    w.stamp=s.t-.16
                elif case=='short':
                    p.road.end=p.c.end=84
                elif case=='fork':
                    p.road.junction[0]=85
                elif case=='split':
                    p.road.split[1]=[70]*len(p.road.p)
                elif case=='bend':
                    p.road.k[45]=.018
                elif case=='sweeper':
                    p.road.k[:60]=[.003]*60
                best,goals=self.sweep(s,p)
                self.assertIn(3.65,goals)
                self.assertIn(-3.65,goals)
                if case in ('actor','post'):
                    self.assertGreater(abs(best.curve.goal),2.8)

    def test_exclude_motorcycles_other_profiles_and_insufficient_braking_room(self):
        for options in (dict(bike=True),dict(speed=29),dict(velocity=31)):
            with self.subTest(**options):
                _,goals=self.sweep(*self.sample(**options))
                self.assertIn(4.65,goals)
