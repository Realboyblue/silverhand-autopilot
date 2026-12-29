"""Disarmed Hoon upset response. Recorded poses do not predict a changed path."""
from dataclasses import replace
from math import cos,sin
import unittest

from pilot import catch_upset
from style import Profile
from test_personality_turn import setup


def pose(s,slip,vz,dt):
    return replace(s,vx=17*cos(slip),vy=-17*sin(slip),vz=vz,
                   seq=s.seq+1,t=s.t+dt,dt=dt)


def fixture(side,hoon=True,speed=37):
    p,s=setup(speed)
    if hoon:
        Profile.parse(str(speed),'0','hoon','1').apply(p)
    p.planner.best.limit=25.
    p.last=pose(s,side*.039,.50,.058)
    p.steer=side*.423
    p.yaw=side*.32
    return p,pose(p.last,side*.066,.92,.034)


class UpsetTest(unittest.TestCase):
    def test_rising_and_falling_slip(self):
        # Synthetic vertical impulse and growing rotation in either direction.
        data=[(.035,1.6-abs(i-2)*.17,.07+i*.024,.22+.06*i,.25+.045*i)
              for i in range(8)]
        for side in (-1,1):
            p,_=fixture(side)
            prev=p.last
            for dt,vz,slip,yaw,prior in data:
                s=pose(prev,side*slip,vz,dt)
                p.plan_time=p.c.world.stamp=s.t
                p.c.world.seq=s.seq
                p.yaw=side*yaw
                steer=catch_upset(p,s,prev,side*slip,.1,side*prior)
                self.assertTrue(max(.48,prior)<=side*steer<=.72)
                self.assertIsNotNone(p.upset)
                prev=s
            s=pose(prev,side*.20,.32,.033)
            self.assertEqual(catch_upset(p,s,prev,side*.20,.1,.25),.25)
            self.assertIsNone(p.upset)

    def test_power_cut_and_braking(self):
        for side in (-1,1):
            p,s=fixture(side)
            steer,gas,brake,hand,_=p.control(s,s,())
            self.assertTrue(.48<side*steer<=.423+6*s.dt)
            self.assertEqual((gas,brake,hand),(0,0,0))
            p,s=fixture(side)
            p.planner.best.limit=12.
            self.assertEqual(p.control(s,s,())[1:4],(0,1,0))
            with self.assertRaisesRegex(ValueError,'slip'):
                p.control(pose(s,side*.421,1.,.03),s,())

    def test_unchanged_without_verified_uncommanded_upset(self):
        for veto in ('precision','johnny','unverified','stale','air','flat','gap',
                     'opposite','owner','weak','pulse','hold','body','threat'):
            with self.subTest(veto=veto):
                p,s=fixture(1,veto not in ('precision','unverified'),
                            dict(precision=22,johnny=29).get(veto,37))
                if veto=='stale': p.c.world.stamp=.8
                if veto=='air': s=replace(s,air=1)
                if veto=='flat': s=replace(s,vz=.53)
                if veto=='gap': s=replace(s,seq=s.seq+1)
                if veto=='opposite': p.yaw=-.4
                if veto=='owner': s=replace(s,epoch='other')
                if veto=='weak': p.last=replace(p.last,vy=-.060*17)
                if veto=='pulse': p.slide.began=p.slide.released=s.t-.3
                if veto=='hold': p.hold_station=40
                if veto=='body': p.planner.best.reason='body'
                if veto=='threat': p.planner.threats=[1]
                cmd=p.control(s,s,())
                self.assertIsNone(p.upset)
                self.assertEqual(cmd[3],0)
