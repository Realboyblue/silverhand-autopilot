"""Uphill terminal reserve is available only on a verified rolling finish."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from bends import start
from corridor import Row
from network import reference
from pilot import Pilot
from style import Profile
from terminal import uphill_room


def fixture():
    goal=100.6-3.78j
    r=reference([(0j,0.,1),(100+0j,20.,1)],goal,37)
    p=Profile.parse('37','0','hoon','1').apply(Pilot(r,r.end,37))
    p.i=r.end-2
    s=replace(start(98+0j,19.6,1+0j,goal,20.2),vx=1.3,vz=.26,fz=.20,seq=14,t=1.)
    c=p.c
    c.ready=c.world.seq=s.seq
    c.world.stamp=s.t
    c.terminal={i:Row(i,s.t,[(20+.2*i,0)]*18) for i in range(-5,6)}
    return p,s


class UphillFinish(unittest.TestCase):
    def test_receding_car_does_not_block_last_metre(self):
        from traffic import Actor
        p,s=fixture()
        w=p.c.world
        car=Actor(119+0j,10,1,24,False,s.t,.2,ordinary_car=True)
        seat=replace(car,pedestrian=True,ordinary_car=False,mounted=True)
        w.observed={'car','seat'}
        w.tracks={'car':car,'seat':seat}
        self.assertTrue(uphill_room(p.c,s))
        for blocked in (replace(seat,mounted=False),replace(car,police=True),
                        replace(car,velocity=-4),replace(car,stamp=.9),
                        replace(car,pos=110+0j)):
            w.tracks['seat']=blocked
            self.assertFalse(uphill_room(p.c,s))

    def test_oblique_rolling_finish_needs_the_whole_strip(self):
        from cmath import exp
        p,s=fixture()
        axis=exp(-.09j)
        s=replace(s,x=98.5,y=-.39,z=20.12,fx=axis.real,fy=axis.imag,
                  vx=1.2*axis.real,vy=1.2*axis.imag)
        p.road.goal=98.5-.39j+axis*(2.8-3.11j)
        self.assertGreater(uphill_room(p.c,s),2.49)
        # The current pose fits here, but the front right corner leaves
        # the supported strip before the projected end.
        p.c.terminal[3].ground[:6]=[(-999,0)]*6
        self.assertEqual(uphill_room(p.c,s),0)

    def test_rolling_short_chord(self):
        p,s=fixture()
        self.assertAlmostEqual(uphill_room(p.c,s),3.)
        cmd=p.uphill_finish(s,s)
        self.assertEqual(cmd[-1],'uphill-finish')
        self.assertEqual(cmd[2:4],(0,0))
        self.assertTrue(0<cmd[1]<=.42)
        del p.c.terminal[4]
        self.assertAlmostEqual(uphill_room(p.c,s),2.)
        self.assertIsNone(p.uphill_finish(replace(s,x=99.6,z=20.34),s))
        with self.assertRaisesRegex(ValueError,'outside arrival gate'):
            p.at_rest(replace(s,vx=0.,vz=0.),s,98+0j,0.,0.,2,True,(0,0,1))

    def test_no_restart_and_veto(self):
        for case in ('stopped','reverse','latched','held','stale','hole','wall','actor',
                     'waiting','downhill','air','outside','precision','bike','tracking','fast'):
            p,s=fixture()
            if case=='stopped': s=replace(s,vx=0.,vz=0.)
            if case=='reverse': s=replace(s,vx=-.6)
            if case=='latched': p.stop.held=s.t
            if case=='held': p.hold_station=p.i
            if case=='stale': p.c.world.stamp-=.21
            if case=='hole': del p.c.terminal[-1]
            if case=='wall': p.c.hits[0]=(100+0j,s.t,s.z)
            if case=='actor': p.c.world.tracks[0]=SimpleNamespace(pos=109+0j)
            if case=='waiting': p.planner.waiting[1]=p.i
            if case=='downhill': s=replace(s,fz=-.2)
            if case=='air': s=replace(s,air=1)
            if case=='outside': p.road.goal-=.6j
            if case=='precision': Profile.parse('22','0','0','0').apply(p)
            if case=='bike': Profile.parse('37','1','0','0').apply(p)
            if case=='tracking': s=replace(s,fy=.2)
            if case=='fast': s=replace(s,vx=3.)
            self.assertIsNone(p.uphill_finish(s,s),case)
