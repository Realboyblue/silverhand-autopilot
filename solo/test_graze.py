"""Severity gates for one swept, typed civilian flank per candidate."""
from dataclasses import replace
from math import isfinite
import unittest

from lattice import Body, Curve, StaticStrip, contact, nearby, objects
from test_full_send import setup


CAR=Body(1+2.28j,10,1,.42,2.75,1.16,.02,.20,ordinary_car=True,identity='a')


def chord(*bodies,graze=True,v=15,t=0.,duration=.1,wide=1.25):
    return contact(v*t,v*(t+duration),1,.42,t,t+duration,bodies,
                   2.8,wide,graze=graze)


class Graze(unittest.TestCase):
    def test_low_normal_parallel_only(self):
        for side in (1,-1):
            car=replace(CAR,pos=1+side*2.28j)
            self.assertEqual(chord(car,graze=False),(True,0.))
            hit,clear=chord(car)
            self.assertFalse(hit)
            self.assertAlmostEqual(clear,-.17)
        for bad in (dict(ordinary_car=False),dict(pos=1+1.99j),dict(axis=-1),
                    dict(v=-1),dict(axis=.99+.14j),dict(error=.19),
                    dict(v=6.8),dict(turn_rate=.05),dict(z=1.4),
                    dict(length=.19,width=.19,pos=.2j),dict(pos=5+2.28j),
                    dict(pos=6+2.28j),dict(pos=5.),dict(pos=1+.15j,v=10-3j)):
            with self.subTest(bad=bad):
                self.assertTrue(chord(replace(CAR,**bad))[0])

    def test_speed_and_uncertainty_apply_to_whole_chord(self):
        # Ego moves laterally relative to a parallel actor. Fast normal
        # approach is a veto even when the final overlap is shallow.
        def sideways(speed):
            return contact(0.,1.5+.1j*speed,1,.42,0.,.1,[CAR],2.8,1.25,graze=True)
        self.assertFalse(sideways(1.)[0])
        self.assertTrue(sideways(1.51)[0])
        self.assertTrue(chord(CAR,wide=1.34)[0])
        self.assertTrue(chord(CAR,t=1.,v=13)[0])
        self.assertTrue(chord(CAR,duration=0.)[0])
        self.assertTrue(chord(replace(CAR,pos=1+2.08j,error=.12))[0])

    def test_second_contact_or_hazard_vetoes_and_no_failed_reservation(self):
        other=replace(CAR,pos=1-2.28j,identity='b')
        allowance=set()
        self.assertEqual(chord(CAR,other,graze=allowance),(True,0.))
        self.assertFalse(allowance)
        post=Body(1,0,1,.42,.19,.19,.08,0)
        self.assertTrue(chord(CAR,post,graze=allowance)[0])
        self.assertFalse(allowance)
        strip=StaticStrip(1,[post],[CAR])
        self.assertTrue(contact(0.,1.5,1,.42,0.,.1,strip,2.8,1.25,graze=allowance)[0])
        self.assertFalse(chord(CAR,graze=allowance)[0])
        self.assertEqual(len(allowance),1)
        self.assertFalse(chord(CAR,t=.1,graze=allowance)[0])
        self.assertTrue(chord(other,t=.1,graze=allowance)[0])
        self.assertTrue(chord(replace(other,identity='a'),t=.1,graze=allowance)[0])

    def test_actor_evidence_expires(self):
        for case in ('fresh','police','pursuing','pedestrian','unseen','stale','uncertain','unknown'):
            p,s=setup()
            w=p.c.world
            a=w.tracks['car']
            if case=='police':a.police=True
            if case=='pursuing':a.pursuing=True
            if case=='pedestrian':a.pedestrian=True
            if case=='unseen':w.observed.clear()
            if case=='stale':a.stamp-=.14
            if case=='uncertain':a.error=.19
            if case=='unknown':a.ordinary_car=False
            self.assertEqual(next(objects(p.c,s)).ordinary_car,case=='fresh',case)

    def test_assess_charges_one_full_send_line_only(self):
        for mode in (22,29,37):
            p,s=setup(mode,speed=16)
            s=replace(s,y=1.6)
            a=p.c.world.tracks['car']
            a.pos,a.velocity=-3.5+3.85j,10.
            bands=p.c.sections(s,0,1.6,branches=True)
            line=Curve(0,1.6,0.,1.6,14.,0.)
            def evaluate():
                bodies=nearby(p.c.road,0,bands[-1][0],list(objects(p.c,s)))
                return p.assess(s,0,1.6,line,bands,bodies)
            o=evaluate()
            if mode!=37:
                self.assertEqual((o.reason,o.graze_m),('body',0.))
                continue
            self.assertEqual(o.reason,'range')
            self.assertTrue(isfinite(o.cost) and 0<o.graze_m<=.4)
            a.pos+=2j
            clean=evaluate()
            self.assertEqual(clean.graze_m,0.)
            self.assertLess(clean.cost,o.cost)
