"""Closed-course Hoon template, exclusions and generation-safe pad checks."""
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest import TestCase
from test_slide import prepared, Slide
from powerslide import PATH, QUARTER, Sequence, quarter_side
from pad import powered_turn, validate
from style import Profile


def course(side=1):
    p,s=prepared()
    p.yaw=0.
    p.road.end=p.end
    p.road.p=[0j]*(p.end+1)
    p.road.f=[1+0j]*(p.end+1)
    p.road.k=[0.]*(p.end+1)
    for j,x,y in PATH:
        p.road.p[p.i+j]=complex(x,y*side)
    p.road.f[p.i+29]=side*1j
    p.road.k[p.i+5:p.i+25]=[side*.078]*20
    p.planner.best.curve.rejoin=False
    p.planner.lag,p.planner.brake=.27,6.
    p.c.rows={j:NS(stamp=s.t,intervals=lambda *_:[(-5,5,0)]) for j in range(41,80,4)}
    return p,replace(s,vx=13.,gas=.45)


class PoweredTurn(TestCase):
    def test_mirrored_course_and_traffic_abort(self):
        for side in (-1,1):
            for mode in ('29','37'):
                p,s=course(side)
                p.profile=Profile.parse(mode,'0','hoon','1')
                p.slide=Slide()
                cmd=lambda r:p.slide.command(p,r,0.,0.,0.,0.,80.,(.6,0,0))
                self.assertEqual(quarter_side(p.road,p.i,s),side)
                self.assertEqual(cmd(s),((1.,0,1),True))
                self.assertEqual(p.slide.power_seq,s.seq)
                self.assertEqual(p.steer,-side*.79)
                p.c.world.tracks[4]=object()
                self.assertEqual(cmd(replace(s,t=1.035,seq=6)),((.6,0,0),False))
                self.assertIsNone(p.slide.power_seq)
                self.assertIsNone(p.slide.turn)
                self.assertIsNotNone(p.slide.released)

    def test_no_transfer_to_other_profiles_or_ambiguous_deck(self):
        for condition in ('gap','precision','car','heading','assist','ground','brake','hold','shape'):
            p,s=course()
            pedals=(.6,0,0)
            if condition=='gap':p.c.world.gaps[1]=0
            if condition=='precision':p.profile=Profile.parse('22','0','0','0')
            if condition=='car':p.profile=Profile.parse('37','0','1','1')
            if condition=='heading':p.road.f[p.i+29]=1.
            if condition=='assist':s=replace(s,assist=5)
            if condition=='ground':p.c.rows.clear()
            if condition=='brake':pedals=(0,.5,0)
            if condition=='hold':p.hold_station=80
            if condition=='shape':p.road.p[p.i+16]+=2j
            self.assertIsNone(Slide().powered(p,s,0.,0.,0.,80.,pedals),condition)

    def test_combination_tag_age_and_car_identity(self):
        fields=b'run 2 23 500 37 0 hoon 1 123 456 20 run'.split()
        a='24 2 500 1 .034 0 0 0 13 0 0 1 0 0 100 1 0 1 1 0 1800 123 456 20 24'.split()
        packet=b'24 1 -.79 1 0 1'
        with self.assertRaises(ValueError):
            validate(packet,23,24,1.01)
        test=lambda f,t:powered_turn(packet,23,24,1.01,f,a,t)
        self.assertEqual(test(fields,1)[1],(-.79,1.,0.,1.))
        for index,value in [(4,b'22'),(5,b'1'),(6,b'1'),(7,b'0')]:
            bad=fields[:]
            bad[index]=value
            with self.assertRaises(ValueError):
                test(bad,1)
        with self.assertRaises(ValueError):
            test(fields,.60)
        a.insert(-1,'5')
        with self.assertRaises(ValueError):
            test(fields,1)
        del a[-2]
        a[19]='1'
        with self.assertRaises(ValueError):
            test(fields,1)

    def test_discontinuity_and_slip_abort(self):
        p,s=course()
        for state in (replace(s,air=1),replace(s,hp=80),replace(s,vy=42),replace(s,t=1.09)):
            q=Sequence(QUARTER,s,1)
            q.step(s,0)
            self.assertEqual(q.step(state,0)[1:],(0,.65,0))
            self.assertTrue(q.abort)
