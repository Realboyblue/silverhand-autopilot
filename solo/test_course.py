# SPDX-License-Identifier: MIT
"""Use fake parked observer frames. No launch, key presses or virtual device."""
import dataclasses as dc
import unittest
import tempfile
from pathlib import Path
from drive import State
from course import Course, Line, clear
from pad import validate

start=State(12,'1','r',3.,.033,-2484,457,24.5,0,0,0,0,1,0,100,0,0,1,1,0,1800,5,-42,8,6)
def world(s=start,extra=''):
    return f'{s.seq} {s.t} '+'0 '*21+extra+' gap 1 1'

class Closed(unittest.TestCase):
    def test_lease(self):
        for change in [dict(planar_speed=1),dict(air=1),dict(mass=3000),dict(assist=2),dict(x=0)]:
            if 'planar_speed' in change:change={'vx':1}
            with self.assertRaises(ValueError):Course('eight',dc.replace(start,**change))
        for key in ('car','epoch','assist','gx','gy','gz'):
            c=Course('doughnut',start,world=world)
            with self.assertRaises(ValueError):c.tick(dc.replace(start,**{key:0}),start,[],0)
        for assist in (0,6):
            s=dc.replace(start,assist=assist)
            c=Course('eight',s,world=world)
            cmd=c.tick(s,s,[],0)
            self.assertGreater(cmd[1],0)
            validate(('12 3 '+' '.join(map(str,cmd[:4]))).encode(),11,12,3.02)
    def test_foreign_traffic_and_damage(self):
        a='900ULL -2480 462 24 0 0 0 0 1 1 '
        self.assertFalse(clear(start,world(extra=a)))
        self.assertFalse(clear(start,world(dc.replace(start,seq=4))))
        self.assertFalse(clear(start,world(dc.replace(start,t=2.6))))
        self.assertTrue(clear(start,world(extra=a.replace('462','520'))))
        for s,w in [(start,lambda:world(extra=a)),(dc.replace(start,hp=99),world)]:
            c=Course('flick',start,world=w)
            self.assertEqual(c.tick(s,start,[],0)[1],0)
            self.assertIn(c.fault,('occupancy','vehicle'))
    def test_drift_runway_is_separate_and_uses_ordinary_controls(self):
        with self.assertRaises(ValueError):
            Course('drift_slalom',dc.replace(start,assist=0))
        with self.assertRaises(ValueError):
            Course('drift_slalom',dc.replace(start,y=540))
        for side in (-1,1):
            c=Course('drift_slalom',start,world=world,side=side)
            self.assertTrue(c.runway)
            a=dc.replace(start,y=602)
            c.begin(a)
            s=dc.replace(a,t=3.04,y=625,vy=15.)
            self.assertEqual(c.trial.step(s)[:4],(.94*side,0.,0.,1))
            s=dc.replace(s,t=3.08,y=629)
            self.assertEqual(c.trial.step(s)[:4],(.94*side,.55,0.,0))
            self.assertEqual(c.trial.step(dc.replace(s,t=3.12,hp=99))[1],0)
        regular=Course('slalom',dc.replace(start,assist=0))
        self.assertTrue(regular.runway)

    def test_rise_matches_breakwater_but_sudden_drop_still_aborts(self):
        from course import north_rise
        c=Course('slalom',start,world=world)
        s=dc.replace(start,y=602)
        c.begin(s)
        crest=dc.replace(start,y=755,z=27.90,t=3.05,vy=16.)
        self.assertAlmostEqual(north_rise(crest),3.4,delta=.04)
        c.trial.step(crest)
        self.assertIsNone(c.trial.failure)
        c.trial.step(dc.replace(crest,z=24.6,t=3.09))
        self.assertEqual(c.trial.failure,'unsafe')

    def test_no_course_substitution(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'line.json'
            p.write_text('[[0,0],[0,1]]')
            with self.assertRaises(ValueError):Line.read(p)
        with self.assertRaises(ValueError):Course('circuit',start)
        with self.assertRaises(ValueError):Course('roam',start)

    def test_short_hitch_requires_continuity_and_live_occupancy_checks(self):
        for change,valid in (({},True),({'x':-2494},False),({'hp':90},False),({'t':3.25},False)):
            s=dc.replace(start,y=540)
            c=Course('eight',s,world=world)
            for i in range(4): c.tick(s,s,[],0)
            self.assertIsNotNone(c.trial)
            c.interrupt(dc.replace(s,**dict({'t':3.09},**change)))
            self.assertEqual(c.fault is None,valid)

    def test_lost_slip_cannot_run_away_under_power(self):
        from performance import Performance
        c=Performance('doughnut',start)
        c.phase='slide'
        c.turn=4.
        c.slip=.12
        c.yaw=.65
        self.assertEqual(c._track(dc.replace(start,vy=9.1))[:4],(-1,0,0,1))
        c.slip=.54
        c.yaw=1.4
        self.assertEqual(c._track(dc.replace(start,vy=6.8))[1:],(1.,0.,0,'slide'))

    def test_eight_regrip_ends_power_before_the_pad_boundary(self):
        from performance import Performance
        for side in (-1,1):
            c=Performance('eight',start,side=side)
            c.phase='slide'
            c.slip=.1*side
            self.assertGreater(c._track(dc.replace(start,vy=9.58))[1],0)
            self.assertIsNone(c.failure)
            c.slip=.47*side
            self.assertGreater(c._track(dc.replace(start,vy=10.8))[1],0)
            c.slip=.01*side
            self.assertEqual(c._track(dc.replace(start,vy=10.8)),(0.,0.,.94,0,'brake'))
            self.assertEqual(c.failure,'eight regained grip at speed')
