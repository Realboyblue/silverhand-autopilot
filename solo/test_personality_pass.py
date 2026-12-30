"""Profile decisions on the same observed road and moving lead."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from corridor import Corridor, Row
from lattice import Curve, Option, Planner
from path import Path
from style import Profile
from traffic import Actor


def approach(mode, speed, offset=0.):
    road=Path([0,150,300,450],mode)
    c=Corridor(road,road.end)
    planner=Planner(c,mode)
    Profile(mode,False,False,False).apply(SimpleNamespace(c=c,planner=planner))
    s=SimpleNamespace(x=50,y=offset,z=.42,planar=speed,fx=1,fy=0,t=1.)
    c.world.tracks={'lead':Actor(106,5,1,.42,False,1.,.1)}
    c.world.stamp=s.t
    c.world.observed={'lead'}
    for j in range(52,137,2):
        c.rows[j]=Row(j,s.t,[(0,0)]*9)
    return planner,s


class PersonalityPass(unittest.TestCase):
    def test_remote_bystander_and_slow_rolling_lead(self):
        p,s=approach(37,14)
        w=p.c.world
        w.tracks['lead'].velocity=3
        w.tracks['walker']=a=Actor(74+24j,0,1,.42,True,1.,.1)
        w.observed.add('walker')
        self.assertTrue(p.remote_track(s,50,'walker',a))
        self.assertGreater(abs(p.plan(s,50,0.,0.,0.).curve.goal),2)
        self.assertIn('walker',w.tracks)
        a.velocity=-4j
        self.assertFalse(p.remote_track(s,50,'walker',a))

    def test_full_send_passes_away_from_parallel_traffic(self):
        for side in (-1,1):
            for mode in (22,29,37):
                p,s=approach(mode,14)
                w=p.c.world
                w.tracks['parallel']=Actor(62+4.85j*side,10,1,.42,False,1.,.1)
                w.observed.add('parallel')
                choice=p.plan(s,50,0.,0.,0.)
                self.assertEqual(choice.curve.goal,-side*3.65 if mode==37 else 0.)
                if mode==37:
                    self.assertEqual(choice.reason,'range')
                    self.assertGreaterEqual(choice.room,65)

    def test_full_send_only_disregards_verified_separate_traffic(self):
        for case in ('clear','approaching','close','turning','drifting','police',
                     'pedestrian','stale','unseen','opposite','blocked','other_side'):
            with self.subTest(case=case):
                p,s=approach(37,18)
                w=p.c.world
                w.tracks['parallel']=car=Actor(60-4.85j,10,1,.42,False,1.,.1)
                w.tracks['rear']=rear=Actor(38+4.85j,10,1,.42,False,1.,.1)
                w.observed.update(('rear','parallel'))
                if case=='approaching': rear.velocity=19
                if case=='close': rear.pos=44+4.85j
                if case=='turning': car.turn_rate=.1
                if case=='drifting': car.velocity+=.34j
                if case=='police': car.police=True
                if case=='pedestrian': car.pedestrian=True
                if case=='stale': car.stamp=.8
                if case=='unseen': w.observed.remove('parallel')
                if case=='opposite': car.heading=-1
                if case=='other_side': car.pos=60+4.85j
                flank=Option(Curve(50,0,0,3.65,34,4),80,24,1,'range',.1,12)
                if case=='blocked': flank.reason='body'
                self.assertIs(p.passing_line(s,50,0,[flank]),
                              flank if case=='clear' else None)

    def test_faster_closing_invites_johnny_earlier_than_precision(self):
        def choice(mode,speed):
            p,s=approach(mode,speed)
            return abs(p.plan(s,50,0.,0.,0.).curve.goal)
        self.assertEqual([choice(m,14) for m in (22,29,37)],[0.,0.,3.65])
        self.assertEqual([choice(m,18) for m in (22,29,37)],[0.,3.65,3.65])
        with patch.object(Planner,'passing_line',return_value=None):
            self.assertEqual(choice(37,14),0.)
            self.assertEqual(choice(29,18),0.)

    def test_next_lead_prefers_existing_side_only_after_clearance(self):
        for mode in (29,37):
            for side in (1,-1):
                e=3.65*side
                p,s=approach(mode,22,e)
                w=p.c.world
                w.tracks['rear']=Actor(40,5,1,.42,False,1.,.1)
                w.observed.add('rear')
                curve=Curve(10,e,0,e,20,0)
                p.best=Option(curve,76,24,0,'range',.1,12)
                p.waiting['rear']=10
                p.observe(s,50)
                self.assertEqual(p.passed,{'rear'})
                self.assertFalse(p.waiting)
                centre=Option(Curve(50,e,0,0,40,5),80,25,0,'range',.1,12)
                opposite=Option(Curve(50,e,0,-e,60,5),80,25,1,'range',.1,12)
                stay=Option(curve,80,25,3,'range',.1,12)
                choices=[centre,opposite,stay]
                p.moving_pass(s,50,choices)
                self.assertEqual(choices,[stay])
                self.assertEqual(stay.limit,25)
                self.assertFalse(p.waiting)
                # A new opposing segment vetoes extending the pass
                # even when already beyond the normal return guard.
                p.c.road.opposing={side:[121]}
                choices=[centre,opposite,stay]
                p.moving_pass(s,50,choices)
                self.assertEqual(choices,[centre,opposite,stay])

    def test_new_authority_rejects_ambiguous_or_infeasible_pass(self):
        for veto in ('pedestrian','police','unobserved','stale','cut_in','oncoming',
                     'stopped','hit','terminal','fork','edge','short','slow','exposed'):
            with self.subTest(veto=veto):
                p,s=approach(37,18)
                w=p.c.world
                w.tracks['other']=other=Actor(82,6,1,.42,False,1.,.1)
                w.observed.add('other')
                if veto=='pedestrian': other.pedestrian=True
                if veto=='police': other.police=True
                if veto=='unobserved': w.observed.remove('other')
                if veto=='stale': other.stamp=.8
                if veto=='cut_in': other.velocity+=2j
                if veto=='oncoming': other.velocity=-8
                if veto=='stopped': other.velocity=0
                if veto=='hit': p.c.hits[1]=(75,1,.42)
                if veto=='terminal': p.c.end=220
                if veto=='fork': p.c.road.split={1:[65]*451}
                flank=Option(Curve(50,0,0,3.65,34,4),80,24,1,'range',.1,12)
                if veto=='edge': flank.reason='edge'
                if veto=='short': flank.room=52
                if veto=='slow': flank.limit=17
                if veto=='exposed': flank.exposure=2
                self.assertIsNone(p.passing_line(s,50,0,[flank]))
