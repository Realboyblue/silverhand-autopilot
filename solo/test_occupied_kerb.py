"""The high right lip may only be used for a slow, occupied departure."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from bends import start
from corridor import Corridor
from network import reference
from sensors import Sensor


def survey(height=.20, *, fine=True):
    r=reference([(0j,0.,1),(180+0j,0.,1)],180,37)
    r.opposing={-1:[],1:[]}
    c=Corridor(r,r.end)
    c.full_send_car=c.parking=True
    c.refine=fine
    def ground(p,z):
        return height if p.imag < -3.05 else 0.
    def strip(q,f,z):
        return [(ground(q+1.6j*k*f,z),0.) for k in range(-4,5)]
    sensor=Sensor(SimpleNamespace(ground=ground,strip=strip),[])
    c.sensor=sensor
    c.token=sensor.token
    s=replace(start(-2.1j,0.,1+0j,180+0j,0.),fx=.986,fy=-.13,fz=-.103,z=.514)
    c.ask(s,0)
    for seq in range(1,7 if fine else 6):
        s=replace(s,seq=seq,t=seq/30)
        sensor.observe(s)
        c.world.refresh(s,sensor.world)
    if not c.accept(s,sensor.road):
        raise AssertionError("missing production survey")
    return c,s


class OccupiedKerb(unittest.TestCase):
    def test_diagonal_front_corner_overlap_requires_lift(self):
        for displacement,expected in ((-1.87,True),(-1.72,False)):
            c,s=survey(.19)
            s=replace(s,y=displacement,z=.472,fx=.992,fy=-.111)
            c.sections(s,0,s.y,branches=True)
            self.assertEqual(c.kerb_release,expected)

    def test_rejoin_speed_and_direction(self):
        from lattice import Planner
        c,s=survey()
        option=Planner(c,37).plan(s,0,s.y,-.13,0)
        self.assertTrue(c.kerb_release)
        self.assertGreater(option.curve.goal,s.y+1)
        self.assertGreater(option.limit,0.)
        self.assertLessEqual(option.limit,2.5)

    def test_occupied_forward_footprint_only(self):
        c,s=survey()
        c.full_send_car=False
        plain=c.sections(s,0,s.y)
        c.full_send_car=True
        result=c.sections(s,0,s.y)
        self.assertTrue(c.kerb_release)
        self.assertEqual([a[1] for a in result[:2]],[-4.,-4.])
        self.assertEqual([a[1] for a in plain[:2]],[-2.8,-2.8])
        self.assertEqual([a[2:] for a in result],[a[2:] for a in plain])
        self.assertEqual(result[2:],plain[2:])
        c.parking=False
        moving=replace(s,vx=2.1)
        c.sections(moving,0,-1.95)
        self.assertTrue(c.kerb_release)
        c.sections(moving,0,-.9)
        self.assertFalse(c.kerb_release)
        c.sections(moving,0,s.y)
        self.assertFalse(c.kerb_release)

    def test_no_approach_or_uncertain_ledge(self):
        for defect in ('speed','air','reverse','coarse','no_lift','in_lane','not_parked',
                       'high','hole','face','post','car','stale','old','median','goal'):
            c,s=survey(.24 if defect=='high' else .2,fine=defect!='coarse')
            if defect=='speed': s=replace(s,vx=1.)
            if defect=='air': s=replace(s,air=1.)
            if defect=='reverse': s=replace(s,vx=-.1)
            if defect=='no_lift': s=replace(s,z=.42)
            if defect=='in_lane': s=replace(s,y=-1.7)
            if defect=='not_parked': c.parking=False
            if defect=='hole': c.rows[5].ground[6]=(-999.,0.)
            if defect=='face': c.rows[5].ground[7]=(.20,.22)
            if defect=='post': c.hits[1]=(4-3.1j,s.t,1.)
            if defect=='car': c.world.tracks[1]=SimpleNamespace(pos=15+0j)
            if defect=='stale': c.world.stamp=s.t-.2
            if defect=='old': c.rows[5].stamp=s.t-.46
            if defect=='median': c.road.opposing[-1]=[5]
            if defect=='goal': c.end=32
            got=c.sections(s,0,s.y,branches=True)
            self.assertFalse(c.kerb_release,defect)
            c.full_send_car=False
            self.assertEqual(got,c.sections(s,0,s.y,branches=True),defect)
