"""Keep a moving centre gap available when the second row draws level."""
import unittest
from lattice import Centerline
from test_personality_pass import approach
from traffic import Actor


class MovingRows(unittest.TestCase):
    def test_gap_with_offset_rows_and_confirmed_passenger(self):
        for side in (-1,1):
            for veto in ('', 'unconfirmed','too_close','police','turn','unseen','pedestrian','stale','post'):
                with self.subTest(side=side,veto=veto):
                    p,s=approach(37,20)
                    w=p.c.world
                    lead=Actor(82,6,1,.42,False,1.,.02)
                    outer=Actor(58+6j*side,10,1,.42,False,1.,.02,ordinary_car=True)
                    npc=Actor(outer.pos,10,1,.62,False,1.,.02,pedestrian=True,mounted=True)
                    w.tracks={'lead':lead,'outer':outer,'npc':npc}
                    w.observed=set(w.tracks)
                    if veto=='unconfirmed': npc.mounted=False
                    if veto=='too_close': outer.pos=58+4.6j*side
                    if veto=='police': outer.police=True
                    if veto=='turn': outer.velocity=10-2j*side
                    if veto=='unseen': w.observed.remove('npc')
                    if veto=='pedestrian': npc.mounted=False;npc.pos=72+side*3j
                    if veto=='stale': npc.stamp=.72
                    if veto=='post': p.c.hits[1]=(99+3j*side,1.,.42)
                    choice=p.plan(s,50,0.,0.,0.)
                    self.assertEqual(isinstance(choice.curve,Centerline),not veto)
                    if not veto:
                        self.assertEqual(choice.curve.goal,3*side)
                        self.assertIn('lead',p.waiting)
