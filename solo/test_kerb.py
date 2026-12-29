"""Full Send car roadside margin through the production strip protocol."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from bends import start
from corridor import Corridor
from network import reference
from sensors import Sensor


def measured(height=.14,*,fine=False,side=-1):
    road=reference([(0j,0.,1),(180+0j,0.,1)],180,37)
    road.opposing={-1:[],1:[]}
    c=Corridor(road,road.end)
    c.full_send_car=True
    c.refine=fine
    def ground(p,z):
        return height if side*p.imag>2.41 else 0.
    def strip(q,f,z):
        return [(ground(q+f*1.6j*i,z),0.) for i in range(-4,5)]
    sensor=Sensor(SimpleNamespace(ground=ground,strip=strip),[])
    c.sensor=sensor
    c.token=sensor.token
    s=replace(start(0j,0.,1+0j,180+0j,0.),vx=5.,gear=1)
    c.ask(s,0)
    for seq in range(1,7 if fine else 6):
        s=replace(s,seq=seq,t=seq/30)
        sensor.observe(s)
        c.world.refresh(s,sensor.world)
    if not c.accept(s,sensor.road):
        raise AssertionError('missing production section batch')
    return c,s


class OutsideMargin(unittest.TestCase):
    def test_usable_low_shoulder_only_inside_measured_near_rows(self):
        for fine in (False,True):
            c,s=measured(fine=fine)
            new=c.sections(s,0,0.)
            branches=c.sections(s,0,0.,branches=True)
            c.full_send_car=False
            stock=c.sections(s,0,0.)
            self.assertEqual([b[1][0] for b in branches],[r[1:4] for r in new])
            self.assertEqual(new[3:],stock[3:])
            for approved,normal in zip(new[:3],stock[:3]):
                self.assertEqual(approved[2:],normal[2:])
                self.assertAlmostEqual(approved[1],normal[1]-.8)

    def test_unchanged_for_missing_high_median_traffic_or_stale(self):
        for invalid in ('high','left','hole','median','steep','unpaired','post','track',
                        'speed','opposing','fork','terminal','old','world','gap','stopped'):
            c,s=measured(.20 if invalid=='high' else .14,side=1 if invalid=='left' else -1)
            for j,row in c.rows.items():
                if invalid=='hole': row.ground[1]=(-999.,0.)
                if invalid=='median': row.ground[0]=(0.,0.)
                if invalid=='steep': row.ground[4]=(.14,-.31)
                if invalid=='unpaired' and j!=5: row.ground[1]=(-999.,0.)
                if invalid=='old': row.stamp=s.t-.45
            if invalid=='post': c.hits[1]=object()
            if invalid=='track': c.world.tracks[1]=object()
            if invalid=='speed': s=replace(s,vx=9.)
            if invalid=='stopped': s=replace(s,vx=0.)
            if invalid=='opposing': c.road.opposing[-1]=[12]
            if invalid=='fork': c.road.junction[0]=18
            if invalid=='terminal': c.end=35
            if invalid=='world': c.world.stamp=s.t-.25
            if invalid=='gap': c.world.gaps[-1]=0
            result=c.sections(s,0,0.,branches=True)
            c.full_send_car=False
            self.assertEqual(result,c.sections(s,0,0.,branches=True),invalid)
