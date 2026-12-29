"""Bounded production preferences with synthetic, disarmed driver inputs."""
from dataclasses import FrozenInstanceError, replace
from math import cos, sin
from pathlib import Path
import pickle
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from drive import state
from lattice import Curve, Option
from path import Path as Road
from pilot import Pilot
from style import GENES, Profile


def driver(**values):
    road=Road([0j,180+0j],29)
    style=Profile.parse('29','0','1','1').with_genes(values)
    pilot=style.apply(Pilot(road,road.end,29))
    pilot.c.update=lambda *_:True
    pilot.c.world.stamp=3.
    pilot.planner.best=Option(Curve(0,0,0,0,30,0),90,23,0,'range',0,12)
    return pilot


def vehicle():
    return state('10 2 car 3 .11 0 0 .42 14 0 0 1 0 0 100 0 0 1 1 0 1800 180 0 0 14'.split())


class GenesTests(unittest.TestCase):
    def test_partial_immutable_and_picklable(self):
        stock=Profile.parse('29','0','1','1')
        trial=stock.with_genes({'steer_preview':.6})
        self.assertNotEqual(trial,stock)
        self.assertEqual(trial.with_genes({}),stock)
        self.assertEqual(stock.genes._asdict(),{k:v[1] for k,v in GENES.items()})
        self.assertEqual(pickle.loads(pickle.dumps(trial)),trial)
        with self.assertRaises(AttributeError):
            trial.genes.throttle=.8
        with self.assertRaises(FrozenInstanceError):
            trial.cruise=50

    def test_reject_invalid_values(self):
        profile=Profile.parse('22','0','1','1')
        for name,(low,default,high) in GENES.items():
            for value in (low,default,high):
                self.assertEqual(getattr(profile.with_genes({name:value}).genes,name),value)
            for value in (low-.001,high+.001,float('nan'),float('inf'),None,True,'1'):
                with self.assertRaises(ValueError):
                    profile.with_genes({name:value})
        for trial in ({'brake':3},{'arrival':8},{'cruise':80},False,[]):
            with self.assertRaises(ValueError):
                profile.with_genes(trial)

    def test_throttle_trim_and_recovery_do_not_override_stops(self):
        profile=Profile.parse('37','0','1','1')
        def power(**values):
            return profile.with_genes(values).throttle(.75,.15,.22,.01,12.,45)
        self.assertAlmostEqual(power(),.625)
        for change in ({'drift_initiation':.1},{'drift_recovery':6},{'throttle':.9}):
            self.assertLess(power(**change),power())
            for speed in ('22','29','37'):
                p=Profile.parse(speed,'0','1','1')
                for value in (-1,-.01,0,.25,.95):
                    original=p.throttle(value,.15,.22,.01,12.,45)
                    new=p.with_genes(change).throttle(value,.15,.22,.01,12.,45)
                    self.assertLessEqual(new,original)
                    self.assertGreaterEqual(new,min(value,0))
                    if value<=0:
                        self.assertEqual(new,value)

    def test_steering_preview_and_response_are_active(self):
        car=replace(vehicle(),fx=cos(.05),fy=sin(.05))
        def steer(**values):
            return abs(driver(**values).control(car,car,())[0])
        self.assertLess(steer(steer_preview=.62),steer())
        self.assertGreater(steer(steer_response=2.15),steer())
        self.assertLessEqual(steer(steer_response=2.15),6*car.dt)

    def test_braking_and_preferences_do_not_relax_support(self):
        def assess(goal=0,**values):
            pilot=driver(**values)
            pilot.road.k[15]=.05
            curve=Curve(0,0,0,goal,34,0)
            return pilot.planner.assess(vehicle(),0,0,curve,[(81,[(-7,7,0)],0)],
                                        {j:[] for j in range(14)})
        base=assess()
        for change in ({'brake_preview':.45},{'corner_entry':.92}):
            self.assertLess(assess(**change).limit,base.limit)
        flank=assess(3.65)
        for change in ({'pass_cost':.8},{'commitment':.4},{'clearance':1.8}):
            new=assess(3.65,**change)
            self.assertGreater(new.cost,flank.cost)
            self.assertEqual((new.room,new.reason,new.limit),(flank.room,flank.reason,flank.limit))
        for boundary in (0,2):
            trial=driver(**{k:v[boundary] for k,v in GENES.items()}).planner
            stock=driver().planner
            for key in ('wide','half','max_curvature','brake','power','lag','lateral'):
                self.assertEqual(getattr(stock,key),getattr(trial,key))

    def test_recovery_delay_never_skips_clearance(self):
        def probe(elapsed,**values):
            pilot=driver(**values)
            car=replace(vehicle(),vx=0.)
            pilot.planner.best.limit=0.
            pilot.stop.held=car.t-1.
            pilot.idle=car.t-elapsed
            pilot.can_back=Mock(return_value=False)
            self.assertEqual(pilot.control(car,car,())[1:4],(0,0,1))
            return pilot.can_back.called
        self.assertTrue(probe(1.2))
        self.assertFalse(probe(1.2,recovery_delay=1.5))
        self.assertTrue(probe(1.6,recovery_delay=1.5))


if __name__=='__main__':
    unittest.main()
