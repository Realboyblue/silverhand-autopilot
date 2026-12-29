"""A slower vehicle and a queue on the inside of an active pass."""
import unittest
from unittest.mock import patch

from corridor import Row
from lattice import Curve, Option, Planner
from test_personality_pass import approach
from traffic import Actor


def queue(side=1):
    p,s=approach(37,11,side*2.7)
    s.speed=s.planar
    s.air=False
    s.fz=0.
    s.seq=10
    r,w=p.c.road,p.c.world
    r.junction=[150]*451
    r.split={side:[150]*451}
    w.tracks={'lead':Actor(50-side*1j,3,1,.42,False,1.,.025),
              'mid':Actor(66,0,1,.42,False,1.,.02),
              'next':Actor(88+side*1.3j,0,1,.42,False,1.,.025)}
    w.observed=set(w.tracks)
    p.waiting={'lead':42,'mid':45}
    p.reservations={k:w.tracks[k] for k in p.waiting}
    p.best=Option(Curve(49,s.y,0,3.65*side,23,2),80,19,-60,'range',.1,12)
    return p,s


class ContinuePass(unittest.TestCase):
    def test_recheck_full_sweep_and_preserve_both_reservations(self):
        for side in (-1,1):
            p,s=queue(side)
            with patch.object(Planner,'extend_flank',side_effect=lambda *a:a[-1]):
                before=p.plan(s,50,s.y,0.,0.)
            p,s=queue(side)
            after=p.plan(s,50,s.y,0.,0.)
            self.assertEqual((before.reason,after.reason),('body','range'))
            self.assertGreater(after.room,before.room+45)
            self.assertGreaterEqual(after.limit,before.limit)
            self.assertTrue(3.65<after.curve.goal*side<4.65)
            self.assertLess(after.exposure,2.)
            self.assertEqual(after.graze_m,0)
            self.assertEqual(set(p.reservations),{'lead','mid'})
            self.assertEqual(p.waiting,{'lead':42,'mid':45})

    def test_vetoes(self):
        for reason in ('pedestrian','police','post','edge','opposing','split',
                       'junction','stale','lost','air','mode','lost_parent'):
            with self.subTest(reason=reason):
                p,s=queue()
                r,w=p.c.road,p.c.world
                if reason in ('pedestrian','police'):
                    w.tracks['actor']=Actor(86+4.45j,0,1,.42,reason=='police',
                                            1.,.1,reason=='pedestrian')
                    w.observed.add('actor')
                if reason=='post': p.c.hits[1]=(85+4.45j,1.,.42)
                if reason=='edge': p.c.rows[88]=Row(88,1.,[(0,0)]*7+[(-999,0)]*2)
                if reason=='opposing': r.opposing={1:[84]}
                if reason=='split': r.split={1:[57]*451}
                if reason=='junction': r.junction=[40]*451
                if reason=='stale': w.stamp=.82
                if reason=='lost': w.observed.remove('lead')
                if reason=='air': s.air=True
                if reason=='mode': p.full_send=False
                if reason=='lost_parent': w.tracks['lead'].stamp=.91
                option=p.plan(s,50,s.y,0.,0.)
                self.assertNotAlmostEqual(option.curve.goal,4.45)


class SplitReturn(unittest.TestCase):
    def trial(self,side):
        p,s=queue(side)
        w=p.c.world
        p.best.reason,p.best.room='split',50
        p.best.curve=Curve(25,s.y,0,s.y,18,2.)
        a=Actor(74+side*6.1j,10,1,.42,False,1.,.1)
        w.tracks={'lead':a}
        w.observed={'lead'}
        p.waiting={'lead':31}
        p.reservations=dict(w.tracks)
        w.gaps[-side]=4
        s.planar=18.
        def assess():
            from lattice import nearby,objects
            bands=p.c.sections(s,50,s.y,branches=True)
            bodies=nearby(p.c.road,50,bands[-1][0],list(objects(p.c,s)))
            if p.merge_intent:
                return p.complete_return(s,50,s.y,0,bands,bodies)
            return p.gap_return(s,50,s.y,0,bands,bodies)
        self.assertIsNone(assess())
        self.assertIsNone(assess())
        w.stamp=a.stamp=s.t=1.11
        return p,s,a,assess

    def test_positive_outer_measurements_prove_an_inward_return(self):
        for side in (-1,1):
            p,s,lead,solve=self.trial(side)
            opt=solve()
            self.assertEqual(opt.curve.goal,0)
            self.assertGreater(opt.room,60)
            self.assertIsNotNone(p.merge_intent)
            p.waiting.clear()
            p.commit(s,50,opt)
            self.assertEqual(solve().curve,opt.curve)
            p.c.world.tracks['ped']=Actor(79,0j,1,.42,False,s.t,.1,pedestrian=True)
            self.assertIsNone(solve())
            self.assertNotIn('lead',p.passed)

    def test_return_preserves_cut_in_and_sensitive_actor_vetoes(self):
        for kind in ('crossing','missing','police','pedestrian','stale','near','gap','other','turning'):
            with self.subTest(kind=kind):
                p,s,a,solve=self.trial(1)
                w=p.c.world
                if kind=='crossing': a.velocity=10-1j
                if kind=='missing': w.observed.clear()
                if kind=='police': a.police=True
                if kind=='pedestrian': a.pedestrian=True
                if kind=='stale': a.stamp=.93
                if kind=='near': a.pos=74+4j
                if kind=='gap': w.gaps[-1]=1
                if kind=='other': w.tracks['ped']=Actor(79,0j,1,.42,False,s.t,.1,pedestrian=True)
                if kind=='turning': a.turn_rate=.38
                self.assertIsNone(solve())
