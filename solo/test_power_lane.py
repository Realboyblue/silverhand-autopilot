"""Disarmed tests for the Full Send chassis thrust clearance."""
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase

from corridor import Corridor, Row
from lattice import Curve, Option, Planner
from pilot import clear_power_lane, power_corridor, powered_stop


class PowerLane(TestCase):
    def setUp(self):
        self.s=SimpleNamespace(assist=5,air=False,gear=7,gas=1,brake=0,
                               planar=38,dt=.03,fz=0,seq=40,t=1.,x=0.,y=0.)
        self.r=SimpleNamespace(p=list(range(301)),f=[1]*301,k=[0]*301,
                               deck=[0]*301,end=300)
        c=self.c=Corridor(self.r,300)
        c.full_send_car=c.flat_out=c.sprint=c.long_range=c.axial_clear=True
        c.ready=c.long_batch=c.last_scan=39
        c.sight=300.
        c.rows={i:Row(i,.96,[(0,0)]*9) for i in range(2,270,4)}
        c.world=SimpleNamespace(stamp=.97,seq=39,origin=0j,forward=1,
                                pitch=0,altitude=.42,tracks={})
        c.hits={0:(50+5j,.94,1.)}
        self.p=Planner(c,37)
        self.p.full_send=True
        self.p.best=Option(Curve(0,0,0,0,32,8),246,52,1,'range',.7,8)
        self.d=SimpleNamespace(c=c,planner=self.p,end=300,plan_time=.97)

    def clear(self,*,gap=246,speed=52,lateral=0,error=0):
        return clear_power_lane(self.d,self.s,0,0j,1,error,lateral,speed,gap)

    def test_outer_returns_are_retained(self):
        for side in (-1,1):
            self.c.hits={0:(50+side*5j,.94,1.)}
            original=dict(self.c.hits)
            self.assertEqual(power_corridor(self.c.hits,0j,1,'range',300,246),0)
            self.assertTrue(self.clear())
            self.assertEqual(self.c.hits,original)
        self.c.hits[1]=(58+1.8j,.96,1.)
        self.assertFalse(self.clear())

    def test_actual_curve_swept_through_full_braking_distance(self):
        # A measured through line can approach an initially distant hit.
        self.c.hits={0:(154+4.5j,.97,1.)}
        self.assertTrue(self.clear())
        for j in range(30,301):
            self.r.p[j]+=1j*min(1.,(j-30)*.01)
        self.assertFalse(self.clear())
        self.r.p=list(range(301))
        self.p.best.curve=replace(self.p.best.curve,goal=3.65)
        self.assertFalse(self.clear())

    def test_unpaired_stale_or_insufficient_road(self):
        self.assertFalse(self.clear(gap=powered_stop(self.s,.27,6.)))
        self.assertFalse(self.clear(speed=42))
        self.assertFalse(self.clear(lateral=.6))
        self.assertFalse(self.clear(error=.4))
        self.assertFalse(self.clear(gap=float('nan')))
        self.r.deck[140]=2.
        self.assertFalse(self.clear())
        self.r.deck[140]=0.
        for obj,key,value in [
            (self.s,'assist',4),(self.s,'air',True),(self.s,'brake',.1),
            (self.c,'long_batch',32),(self.c,'axial_clear',False),
            (self.c,'rows',{20:self.c.rows[22]}),(self.c,'sight',170),(self.c,'long_range',False),
            (self.p.best,'reason','body'),(self.p.best,'age',.9),
            (self.p,'waiting',{1:1}),(self.p,'threats',(1,)),
            (self.c.world,'tracks',{1:1}),(self.c.world,'stamp',.80),
            (self.c,'transient',[(1j,.65)]),(self.c,'crests',{175:2}),
            (self.d,'plan_time',.75)]:
            with self.subTest(key=key):
                old=getattr(obj,key)
                setattr(obj,key,value)
                self.assertFalse(self.clear())
                setattr(obj,key,old)

    def test_short_survey_requires_complete_stop_and_outer_clearance(self):
        self.s.planar=16
        self.c.long_range=False
        self.c.sight=86
        self.p.best.room=80
        self.c.hits={1:(30+6j,.94,1.)}
        self.assertTrue(self.clear(speed=25,gap=76))
        self.c.hits[2]=(32+2j,.94,1.)
        self.assertFalse(self.clear(speed=25,gap=76))
        del self.c.hits[2]
        self.s.planar=22
        self.assertFalse(self.clear(speed=29,gap=56))
