"""Disarmed car control tests on the same selected, supported trajectory."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from bends import start
from lattice import Curve, Option
from network import reference
from pilot import Pilot, turn_response
from rollout import run
from style import Profile
from test_slide import corner


def setup(speed,bike=False):
    road=reference([(0j,0,1),(200+0j,0,1)],200,speed)
    p=Profile.parse(str(speed),str(int(bike)),'1','1').apply(Pilot(road,road.end,speed))
    p.plan_time=p.c.world.stamp=1.
    p.c.world.seq=12
    p.c.world.gaps={-1:3,1:3}
    p.c.update=lambda *_:False
    p.planner.best=Option(Curve(0,0,0,0,30,0),80,15.5,0,'range',0,9.)
    s=replace(start(0j,0,1+0j,200,0,bike),vx=14.,gear=2,t=1.,seq=12)
    return p,s


def turn(p,s,a,b):
    # The short preview sees two consecutive 4 m curvature averages.
    p.road.k[1:9]=[a]*4+[b]*4
    return turn_response(p,s,4,(a+b)/2,0.,0.,0.)


class TurnPersonality(unittest.TestCase):
    def test_entry_symmetry_and_earlier_pickup_on_opening_bend(self):
        for side in (-1,1):
            responses=[]
            for speed in (22,29,37):
                p,s=setup(speed)
                entry,power=turn(p,s,side*.006,side*.014)
                unwind,exit_power=turn(p,s,side*.014,side*.006)
                self.assertEqual(unwind,0.)
                responses.append((side*entry,power,exit_power))
            precision,johnny,full=responses
            self.assertEqual(precision,(0.,0.,0.))
            self.assertTrue(all(0<a<b for a,b in zip(johnny,full)))
            self.assertTrue(johnny[1]<johnny[2] and full[1]<full[2])
            self.assertEqual(turn(*setup(37,True),side*.006,side*.014),(0.,0.))

    def test_real_pedals_keep_same_speed_ceiling_and_brake(self):
        def command(mode,limit):
            p,s=setup(mode)
            p.planner.best.limit=limit
            _,gas,brake,hand,log=p.control(s,s,())
            self.assertEqual(float(log.split(',')[3]),limit)
            return gas,brake,hand
        power=[command(speed,15.5)[0] for speed in (22,29,37)]
        self.assertTrue(power[0]<power[1]<power[2])
        for limit in (14.,11.):
            self.assertEqual(command(22,limit),command(29,limit))
            self.assertEqual(command(22,limit),command(37,limit))
        self.assertGreater(command(37,11.)[1],.9)

    def test_no_extra_power_when_loaded_or_clearance_uncertain(self):
        for veto in ('hold','body','edge','narrow','junction','gap','stale','crest','traffic'):
            p,s=setup(37)
            if veto=='hold': p.hold_station=40
            if veto in ('body','edge'): p.planner.best.reason=veto
            if veto=='narrow': p.planner.best.width=4
            if veto=='junction': p.road.junction[0]=18
            if veto=='gap': p.c.world.gaps[-1]=0
            if veto=='stale': p.plan_time=.75
            if veto=='crest': p.c.crests[10]=11.
            if veto=='traffic': p.c.world.tracks[1]=object()
            self.assertEqual(turn(p,s,.006,.014),(0.,0.),veto)
        p,s=setup(37)
        self.assertEqual(turn(p,s,-.01,.01),(0.,0.))
        p.yaw=.51
        self.assertEqual(turn(p,s,.015,0.)[1],0.)

    def test_catch_rotating_tail_then_stop_countersteering(self):
        for side in (-1,1):
            for speed in (29,37):
                p,s=setup(speed)
                p.yaw=side*.49
                def catch(slip):
                    return turn_response(p,s,4,side*.02,side*slip,0.,0.)
                steer,power=catch(.11)
                self.assertTrue(-.005<=side*steer<0)
                self.assertLess(power,0.)
                self.assertEqual(catch(.07)[1]<0,speed==29)
                p.yaw=side*.13
                self.assertEqual(catch(.11)[0],0.)

    def test_precision_controls_identical_across_complete_bend(self):
        original=[]
        trial=[]
        with patch('pilot.turn_response',return_value=(0.,0.)):
            before=run(corner(),'precision',trace=original)
        after=run(corner(),'precision',trace=trial)
        self.assertTrue(before['arrived'] and after['arrived'])
        # Exclude the label which contains wall-clock computation latency.
        self.assertEqual([x[:-1] for x in original],[x[:-1] for x in trial])

    def test_hitch_cancels_hoon_pulse_and_preserves_regrip(self):
        p,s=setup(37)
        Profile.parse('37','0','hoon','1').apply(p)
        pulse=p.slide
        pulse.began=s.t-.1
        pulse.last=s
        p.invalidate(s)
        self.assertIsNot(p.slide,pulse)
        self.assertIsNone(p.slide.last)
        self.assertEqual(p.slide.released,s.t)
        p.invalidate(replace(s,t=s.t+.2))
        self.assertEqual(p.slide.released,s.t)
        def pedals(t):
            return p.slide.command(p,replace(s,t=t),0.,0.,0.,.03,60.,(.6,0,0))
        self.assertEqual(pedals(s.t+.1),((0,0,0),False))
        self.assertTrue(0<pedals(s.t+.4)[0][0]<.6)
        self.assertEqual(pedals(s.t+1.),((.6,0,0),False))
