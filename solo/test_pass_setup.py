"""A verified shift can start before the overlap enters sight."""
import unittest
from dataclasses import replace
from lattice import Curve,Option
from test_personality_pass import approach


class Setup(unittest.TestCase):
    def test_measure_the_whole_transition_before_early_pullout(self):
        for side in (-1,1):
            p,s=approach(37,24)
            r,w=p.c.road,p.c.world
            r.deck=[0.]*len(r.p)
            r.junction=[300]*len(r.p)
            r.opposing={}
            r.split={}
            w.gaps[side]=2
            lead=replace(w.tracks['lead'],velocity=14,ordinary_car=True)
            w.tracks['lead']=lead
            curve=Curve(50,0,0,side*3.65,49,6)
            shift=Option(curve,84,29,1,'range',.2,10)
            def choice(option=shift):
                return p.passing_line(s,50,0,[option])
            self.assertIs(choice(),shift)
            for change in [dict(velocity=22),dict(velocity=14+1j),dict(police=True),
                           dict(pedestrian=True),dict(stamp=.8),dict(ordinary_car=False)]:
                w.tracks['lead']=replace(lead,**change)
                self.assertIsNone(choice(),change)
            w.tracks['lead']=lead
            for change in [dict(room=72),dict(exposure=.3),dict(graze_m=.01),
                           dict(curve=replace(curve,length=79))]:
                self.assertIsNone(choice(replace(shift,**change)),change)
            r.junction[50]=140
            self.assertIsNone(choice())
            r.junction[50]=300
            r.opposing={side:[190]}
            self.assertIsNone(choice())
            r.opposing={}
            w.gaps[side]=1
            self.assertIsNone(choice())
