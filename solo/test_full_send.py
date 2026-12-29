"""Passing requires fresh perception. A rear-end hit is never a side squeeze."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from corridor import Corridor,Row
from lattice import Planner,Body,Curve,Option,contact
from network import reference
from style import Profile
from traffic import Actor
from bends import start

def setup(mode=37,speed=12):
    road=reference([(0j,0,1),(240+0j,0,1)],240,mode)
    road.opposing={1:list(range(0,150,12)),-1:[]}
    c=Corridor(road,road.end)
    p=Planner(c,mode)
    Profile(mode,False,False,False).apply(SimpleNamespace(c=c,planner=p))
    w=c.world
    s=replace(start(0j,0,1+0j,240,0),vx=speed,gear=2,t=1.,seq=13)
    w.seq,w.stamp,w.altitude,w.forward,w.origin,w.pitch=s.seq,s.t,.42,1,0,0
    w.gaps={1:3,-1:3}
    w.outbound[1]=2
    w.observed={'car'}
    w.tracks={'car':Actor(20,0,1,.42,False,s.t,0,ordinary_car=True)}
    for j in range(2,88,2):
        c.rows[j]=Row(j,s.t,[(0,0)]*9)
    return p,s

class DrivingSpace(unittest.TestCase):
    def test_borrow_requires_both_sweeps_and_long_visibility(self):
        for veto in ('','missing','police','ped','oncoming','fork','blocked','precision','stale','crest'):
            with self.subTest(veto=veto):
                p,s=setup(22 if veto=='precision' else 37)
                w=p.c.world
                if veto=='missing': w.outbound[1]=1
                if veto=='police': w.tracks['car'].police=True
                if veto=='ped': w.tracks['car'].pedestrian=True
                if veto=='oncoming':
                    w.tracks['x']=Actor(72+3.65j,-20,-1,.42,False,s.t,0)
                    w.observed.add('x')
                if veto=='fork':p.c.road.junction[0]=40
                if veto=='blocked':p.c.hits[1]=(41+1.55j,s.t,.42)
                if veto=='crest':p.c.road.deck[48]=3
                if veto=='stale':w.stamp=.79
                p.plan(s,0,0.,0.,0.)
                self.assertEqual(bool(p.outbound),not veto)

    def test_side_contact_excludes_unidentified_or_crossing_traffic(self):
        def hit(a,brush=True):
            return contact(0,1,1,.42,0,.4,[a],2.8,1.25,brush=brush)[0]
        car=Body(1+2.16j,0,1,.42,2.75,1.16,.03,.01,ordinary_car=True)
        self.assertTrue(hit(car,False))
        self.assertFalse(hit(car))
        for changes in (dict(ordinary_car=False),dict(pos=5.),dict(pos=1+1.9j),
                        dict(axis=-1),dict(v=-1j),dict(error=.35)):
            self.assertTrue(hit(replace(car,**changes)))

    def test_resume_only_from_fresh_position_on_original_side(self):
        for case in ('good','stale','lost','police','expired','blocked'):
            p,s=setup()
            p.c.road.opposing={}
            p.resume_pass=(frozenset(['car']),1,.9 if case=='expired' else 1.45)
            w=p.c.world
            if case=='lost':w.observed.clear()
            if case=='police':w.tracks['car'].police=True
            if case=='stale':w.tracks['car'].stamp=.2
            opts=[Option(Curve(0,1,0,y,25,3),62,20,0,'body' if case=='blocked' else 'range',0.,9.) for y in (-3.65,0,3.65)]
            p.resume_choice(s,0,1.,opts)
            self.assertEqual(bool(p.waiting),case=='good')
            if case=='good':self.assertEqual([o.curve.goal for o in opts],[3.65])

    def test_squeeze_only_spends_side_margin_on_identified_car(self):
        for veto in ('','johnny','fast','nose','pedestrian','police','unknown','stale','expiry','damage'):
            with self.subTest(veto=veto):
                p,s=setup(29 if veto=='johnny' else 37,7 if veto=='fast' else 1.5)
                car=p.c.world.tracks['car']
                car.pos=1+2.16j
                if veto=='nose': car.pos=5.
                if veto=='pedestrian': car.pedestrian=True
                if veto=='police': car.police=True
                if veto=='unknown': car.ordinary_car=False
                if veto=='stale':car.stamp-=.2
                if veto=='expiry':p.squeeze_start=(-3.,0,s.hp)
                if veto=='damage':p.squeeze_start=(.3,0,s.hp+1.)
                o=p.plan(s,0,0.,0.,0.)
                self.assertEqual(o.reason=='squeeze',not veto)
                if not veto:self.assertLessEqual(o.limit,3.)

    def test_clear_oncoming_side_can_actually_win(self):
        p,s=setup()
        for row in p.c.rows.values():
            row.ground[:3]=[(-999,0)]*3
        o=p.plan(s,0,0.,0.,0.)
        self.assertEqual(o.curve.goal,3.65)
        self.assertGreater(o.limit,10)
