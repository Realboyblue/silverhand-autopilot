"""Full Send lane-line passes use the ordinary body and road sweep."""
import unittest
from unittest.mock import patch
from corridor import Row
from lattice import Centerline, Planner
from test_personality_pass import approach
from traffic import Actor


def rows(side=1,gap=5.1,speed=0,mode=37):
    p,s=approach(mode,22)
    w=p.c.world
    w.tracks={k:Actor(93+1j*side*(2.5+sign*gap/2),speed,1,.42,False,1.,.025)
              for k,sign in [('lead',-1),('other',1)]}
    w.observed=set(w.tracks)
    return p,s


class CenterlineTests(unittest.TestCase):
    def test_closed_loop_approach_from_verge_bias(self):
        # The narrow right verge biases the approaching car well off the
        # lane reference before the pair is visible. Neither outside flank
        # is available. Verify passage with relative positions in the trace.
        from scenarios import Case,Network,Scene,start
        from rollout import run
        from sensors import Body
        road=dict(id=1,width=10,flags=17,group=2,exits=[],incoming=[],
                  points=[[0,0,7],[480,0,7]],
                  polygon=[[0,-2.5],[480,-2.5],[480,7.5],[0,7.5]])
        cars=[Body(j+1,135+1j*(2.5+side*5.95/2),1,7.42,3)
              for j,side in enumerate((-1,1))]
        case=Case(42,'queue',start(20,7,1,420,7),cars,Scene(Network([road])))
        trace=[]
        result=run(case,'full',limit=35,trace=trace)
        self.assertTrue(result['arrived'],result)
        self.assertFalse(result['collision'])
        alongside=[(y,speed) for t,x,y,z,speed,*_ in trace if abs(x-(135+3*t))<3]
        self.assertTrue(alongside)
        self.assertTrue(all(abs(y-2.5)<.45 and speed>12 for y,speed in alongside))

    def test_no_cross_lane_launch_from_opposite_flank(self):
        p,s=rows()
        s.y=-1.6
        self.assertNotIsInstance(p.plan(s,50,s.y,0.,0.).curve,Centerline)

    def test_real_planner_chooses_measured_line_and_reserves_lead(self):
        for side in (-1,1):
            for gap,v in ((5.1,0),(5.95,3)):
                before,s=rows(side,gap,v)
                before.c.hits[1]=(90-3j*side,1.,.42)
                with patch.object(Planner,'centerline',return_value=None):
                    follow=before.plan(s,50,0.,0.,0.)
                self.assertEqual(follow.reason,'body')
                self.assertLess(follow.limit,22)
                p,s=rows(side,gap,v)
                p.c.hits[1]=(90-3j*side,1.,.42)
                p.c.world.tracks['far']=Actor(88+19j,0,1,.42,False,1.,.1,True)
                p.c.world.observed.add('far')
                o=p.plan(s,50,0.,0.,0.)
                self.assertIsInstance(o.curve,Centerline)
                self.assertAlmostEqual(o.curve.goal,side*2.5)
                self.assertGreaterEqual(o.limit,22)
                self.assertEqual(p.waiting,{'lead':50})
                self.assertEqual(o.reason,'range')
                # No switch or widening while the lead is unresolved.
                choices=list(p.targets(60,side*.2,0.,s,0.))
                self.assertTrue(all(isinstance(c,Centerline) and c.goal==o.curve.goal
                                    for c in choices))
        for mode in (22,29):
            p,s=rows(mode=mode)
            self.assertNotIsInstance(p.plan(s,50,0.,0.,0.).curve,Centerline)

    def test_vetoes(self):
        for case in ('junction','split','opposing','police','pedestrian','closing',
                     'unseen','stale','narrow','post','road','moving'):
            with self.subTest(case=case):
                p,s=rows(gap=4.8 if case=='narrow' else 5.1,speed=3 if case=='moving' else 0)
                w=p.c.world
                a=w.tracks['other']
                if case=='junction': p.c.road.junction=[68]*451
                if case=='split': p.c.road.split={1:[70]*451}
                if case=='opposing': p.c.road.opposing={1:[110]}
                if case=='police': a.police=True
                if case=='pedestrian': a.pedestrian=True
                if case=='closing': a.velocity=-1j
                if case=='unseen': w.observed.remove('other')
                if case=='stale': a.stamp=.81
                if case=='post': p.c.hits[1]=(96+2.5j,1.,.42)
                if case=='road':
                    p.c.rows[92]=Row(92,s.t,[(0 if k<=4 else -999,0) for k in range(9)])
                self.assertNotIsInstance(p.plan(s,50,0.,0.,0.).curve,Centerline)

    def test_below_2_6_lost_lead_needs_observed_gap_and_sweep(self):
        p,s=rows()
        p.plan(s,50,0.,0.,0.)
        w=p.c.world
        w.tracks.clear()
        w.observed.clear()
        s.x,s.y=108.,2.5
        for j in range(110,195,2):
            p.c.rows[j]=Row(j,s.t,[(0,0)]*9)
        w.gaps[-1]=2
        p.plan(s,108,2.5,0.,0.)
        self.assertIn('lead',p.waiting)
        w.gaps[-1]=3
        o=p.plan(s,108,2.5,0.,0.)
        self.assertIn('lead',p.cleared)
        self.assertEqual(o.curve.goal,0.)
