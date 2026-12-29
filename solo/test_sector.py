from types import SimpleNamespace as Node
import json
import unittest

from sector import Sectors


class SectorTests(unittest.TestCase):
    def setUp(self):
        self.log = Sectors()
        self.pilot = Node(i=0,road=Node(k=[0.]*400))
        self.t = 0.

    def sample(self, station, speed=12., side=0., dt=.1, *, near=False, pedal=0.):
        self.t += dt
        self.s = Node(t=self.t,dt=dt,planar=abs(complex(speed,side)),
                      speed=speed,fx=1.,fy=0.,vx=speed,vy=side,
                      x=299 if near else 0,y=0.,z=.42,gx=300.,gy=0.,gz=0.)
        self.pilot.i = station
        p = None if station is None else self.pilot
        self.log.tick(p,self.s,(0.,pedal,0.,0.),"drive")

    def finish(self, **kwargs):
        output = self.log.finish(kwargs,self.s)
        json.dumps(output,allow_nan=False)
        return output

    def test_sector_interpolation_and_no_reverse_credit(self):
        self.sample(30)
        self.sample(80)
        self.sample(35,-1.5)
        self.sample(80)
        self.sample(140)
        metrics = self.finish()
        self.assertEqual(metrics["station_progress"],110)
        self.assertEqual([s["station"] for s in metrics["milestones"]],[25,50,75,100])
        self.assertAlmostEqual(metrics["first_100_s"],.4833)
        self.assertEqual(self.finish(),metrics)

    def test_rejoin_and_replacement_do_not_invent_progress(self):
        self.sample(None)
        self.sample(0)
        self.sample(27)
        self.sample(None)
        self.sample(27)
        self.pilot.road=Node(k=[0.]*400)
        self.sample(138)
        out=self.finish()
        self.assertTrue(out["route_changed"])
        self.assertEqual(out["station_progress"],27)
        self.assertIsNone(out["first_100_s"])

    def test_corner_hysteresis_apex_and_incomplete(self):
        self.pilot.road.k[1:6]=[.03,.08,.021,.012,-.055]
        for j,v in enumerate((16.,15.,10.,11.,13.,12.)):
            self.sample(j,v)
        self.sample(1,-1)
        self.sample(5)
        out=self.finish()
        self.assertEqual(len(out["corners"]),1)
        self.assertEqual(out["corners"][0]["apex_mps"],10.)
        self.assertEqual(out["corner_entry_mps"],15.)
        self.assertEqual(out["corner_exit_mps"],13.)
        self.assertTrue(out["incomplete_corner"])

    def test_recovery_requires_stable_forward_motion(self):
        self.sample(0,10.,2.)
        self.sample(1,10.,1.5)
        self.sample(2,0.)
        self.sample(1,-2.)
        self.sample(0,-1.)
        self.sample(1,2.)
        self.sample(2,8.)
        self.assertTrue(self.finish()["reverse_unresolved"])
        self.sample(3,9.)
        self.sample(4,9.)
        out=self.finish()
        self.assertAlmostEqual(out["slip_s"],.2)
        self.assertAlmostEqual(out["slip_recovery_s"],.9)
        self.assertAlmostEqual(out["reverse_s"],.2)
        self.assertAlmostEqual(out["reverse_recovery_s"],.5)
        self.assertFalse(out["slip_unresolved"])
        self.assertFalse(out["reverse_unresolved"])

    def test_nonterminal_long_stop_and_unavailable_measurements(self):
        for _ in range(24):
            self.sample(1,0.,pedal=.7)
        for _ in range(32):
            self.sample(2,0.,near=True)
        stats=self.finish(reason='no net progress')
        self.assertTrue(stats["immobilized"])
        self.assertEqual(stats["immobilizations"],1)
        self.assertEqual(stats["immobilized_s"],2.4)
        self.assertEqual(stats["stopped_throttle_s"],2.4)
        self.assertIsNone(stats["collision_speed_mps"])
        self.assertIsNone(stats["police_evasion"])
        self.assertIsNone(stats["damage"])

    def test_collision_after_last_tick_and_invalid_sample(self):
        self.sample(None)
        self.s.planar=float("nan")
        self.log.tick(None,self.s,(0,0,0,0),"survey")
        self.s.planar=17.
        out=self.finish(collision=True)
        self.assertEqual(out["collision_speed_mps"],17.)
        self.assertEqual(out["invalid_samples"],1)
        self.assertIsNone(out["corner_entry_mps"])
        self.assertIsNone(out["slip_recovery_s"])
