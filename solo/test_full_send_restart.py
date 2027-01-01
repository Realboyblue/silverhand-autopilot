"""Disarmed regression cases for private continuity.16."""
from dataclasses import replace
from unittest import TestCase

from lattice import Curve, Option
from test_full_send import setup
from test_pinched_exit import setup as stopped_edge
from test_nudge import stopped
from pilot import power_traffic_clear
from challenges import make
from rollout import run


class RollingCommitment(TestCase):
    def test_verified_shift_survives_steering_delay_only_on_current_sweep(self):
        planner,s=setup(speed=16)
        road,w=planner.c.road,planner.c.world
        road.opposing={}
        road.split={}
        road.junction=[220]*len(road.p)
        car=w.tracks['car']
        car.pos,car.velocity=26.,5.
        line=Curve(-1,0,0,-3.65,32,4)
        fresh=Option(line,82,25,1,'range',.1,9.)
        planner.best=replace(fresh)
        keep=lambda choices:planner.continue_shift(s,0,0.,choices)
        self.assertIs(keep([fresh]),fresh)
        for veto in (replace(fresh,room=22),replace(fresh,reason='body'),
                     replace(fresh,curve=replace(line,start=0)),replace(fresh,exposure=3)):
            self.assertIsNone(keep([veto]))
        for change in (dict(velocity=5+2j),dict(pedestrian=True),dict(police=True),
                       dict(stamp=.5),dict(ordinary_car=False)):
            w.tracks['car']=replace(car,**change)
            self.assertIsNone(keep([fresh]))

    def test_receding_bystander_does_not_cancel_ordinary_contact_exit(self):
        planner,s,target=stopped()
        w=planner.c.world
        w.tracks['distant']=replace(target,pos=-35.,velocity=0.)
        w.observed.add('distant')
        self.assertEqual(planner.plan(s,30,0.,0.,0.).reason,'squeeze')
        self.assertEqual(len(w.tracks),2)

    def test_extra_pull_after_clearance_only(self):
        planner,s=setup(speed=16)
        s=replace(s,assist=5)
        w=planner.c.world
        car=replace(w.tracks['car'],pos=-22+3j,velocity=8.)
        w.tracks['car']=car
        self.assertTrue(power_traffic_clear(planner,s,0j,1))
        for change in (dict(pos=-10.),dict(pos=10.),dict(velocity=19.),
                       dict(police=True),dict(pedestrian=True),dict(velocity=8+3j),
                       dict(ordinary_car=False),dict(stamp=.8)):
            w.tracks['car']=replace(car,**change)
            self.assertFalse(power_traffic_clear(planner,s,0j,1))


class DividerRecovery(TestCase):
    def test_no_traffic_required_to_measure_the_exit(self):
        for side in (-1,1):
            pilot,sensor,car=stopped_edge(side)
            sensor.bodies=[]
            first=s=car.state
            while s.t<8 and s.x<60:
                scan=sensor.observe(s)
                cmd=pilot(s,first,scan)
                if cmd[-1]=='back':
                    self.assertTrue(pilot.c.reverse_support(s,pilot.reverse_k))
                    self.assertGreater(side*pilot.reverse_k,0)
                s=car.step(cmd[:4],.04)
            self.assertGreaterEqual(s.x,60)
            self.assertEqual(pilot.planner.retries,1)

    def test_keep_split_scan_when_centre_is_obstructed(self):
        trial=run(make(7210603,'obstruction',3),'full',limit=80,hoon=True)
        self.assertTrue(trial['arrived'])
        self.assertFalse(trial['collision'])
