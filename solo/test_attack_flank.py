"""A conditional pass proof can authorize departure, never a blind return."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from test_personality_pass import approach
from lattice import Curve, Option


class AttackFlank(unittest.TestCase):
    def setUp(self):
        p,s=approach(37,5)
        self.p,self.s=p,s
        r,w=p.c.road,p.c.world
        r.deck=[0.]*len(r.p)
        r.split={1:[62]*len(r.p)}
        r.opposing={}
        w.tracks['lead']=replace(w.tracks['lead'],pos=60)
        self.follow=Option(Curve(50,0,0,0,11,1),10,8,-12,'body',.1,8)
        self.out=Option(Curve(50,0,0,3.65,22,1),39,11,-32,'split',.1,8)

    def choose(self,reason='range'):
        def assess(s,i,e,curve,bands,bodies):
            self.assertGreater(curve.merge,73)
            self.assertLess(curve.merge+curve.rejoin,112)
            return replace(self.out,curve=curve,reason=reason,room=76.)
        with patch.object(self.p,'assess',side_effect=assess):
            return self.p.attack_flank(self.s,50,0,[],[],[self.out],self.follow)

    def test_conditional_proof_only_reserves_actual_lead(self):
        self.assertIs(self.choose(),self.out)
        self.assertFalse(self.out.curve.rejoin)
        self.assertEqual(self.p.waiting,{'lead':50})
        self.assertIs(self.p.reservations['lead'],self.p.c.world.tracks['lead'])
        self.p.c.world.observed.clear()
        self.p.observe(self.s,51)
        self.assertIn('lead',self.p.waiting)

    def test_keep_follow_without_car_or_return_evidence(self):
        p=self.p
        for obj,key,value in ((p.c,'full_send_car',False),(p,'full_send',False),
                (p,'wide',.62),(p.c.world,'observed',set()),
                (p.c.road,'opposing',{1:[83]}),(p.c.road,'split',{1:[48]*len(p.c.road.p)})):
            with self.subTest(key=key),patch.object(obj,key,value):
                self.assertIs(self.choose(),self.follow)
        self.assertIs(self.choose('body'),self.follow)
        self.assertFalse(p.waiting)

    def test_rolling_flank_spends_road_before_following(self):
        self.s.planar=10.
        self.p.c.world.tracks['lead']=replace(self.p.c.world.tracks['lead'],pos=68)
        self.follow.room=26
        # Leave enough room for the return before the fork.
        self.p.c.road.split[1]=[95]*len(self.p.c.road.p)
        self.out.reason='body'
        pick=lambda:self.p.open_flank(self.s,50,1.6,[self.follow,self.out],self.follow)
        w=self.p.c.world
        for flags in ({'police':True},{'pedestrian':True}):
            w.tracks['hazard']=replace(w.tracks['lead'],pos=75+3j,**flags)
            w.observed.add('hazard')
            self.assertIs(pick(),self.follow)
        del w.tracks['hazard']
        self.assertIs(pick(),self.out)
        self.assertIn('lead',self.p.reservations)
