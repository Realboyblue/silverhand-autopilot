# SPDX-License-Identifier: MIT
"""Practice-only slalom comparisons on identical gate geometry."""
import dataclasses
import sys
import unittest
from pathlib import Path
from test_course import start,world
from course import Course
from performance import Performance

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from performance_score import Sample,evaluate

class GateSpeeds(unittest.TestCase):
    def test_parked_street_only(self):
        for kind in ('pace_slalom','drift_slalom'):
            for invalid in (dict(assist=0),dict(air=True),dict(vx=2),dict(x=-2420)):
                with self.assertRaises(ValueError):
                    Course(kind,dataclasses.replace(start,**invalid),world=world)
            c=Course(kind,start,world=world)
            self.assertTrue(c.runway)
            c.begin(start)
            self.assertIsNotNone(c.trial.elevation)
            self.assertEqual(c.trial.step(dataclasses.replace(start,vy=22.1))[1],0)
            self.assertEqual(c.trial.failure,'unsafe')
        with self.assertRaises(ValueError):
            Performance('slalom',start,entry=20)
        with self.assertRaises(ValueError):
            Performance('pace_slalom',start,entry=21)
        self.assertEqual(Performance('slalom',start).entry,16.)
        self.assertEqual(Performance('pace_slalom',start).entry,20.)

    def test_gate_crossings_alone_are_not_drift(self):
        def drive(i,x,y):
            return Sample(.1*i,x,y,0,15 if x<=158 else 0,0,0,0,.5 if x<158 else 0,0,0,
                          'slalom' if x<158 else 'brake' if x==158 else 'hold')
        a=[drive(i,x,2*(-1)**((x-30)//22) if 30<=x<=140 and not (x-30)%22 else 0)
           for i,x in enumerate(range(0,176,2))]
        self.assertTrue(evaluate('pace_slalom',a)['passed'])
        self.assertFalse(evaluate('drift_slalom',a)['passed'])
        a[15]=dataclasses.replace(a[15],y=-2)
        self.assertFalse(evaluate('pace_slalom',a)['passed'])
