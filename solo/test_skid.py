"""A tracker cutout is terminal for that trajectory, even under a live trip."""
from concurrent.futures import Future
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase

from engine import Profile, Trip, select
from scenarios import fixture
from sensors import Sensor


class Skid(TestCase):
    def trip(self,style='37'):
        case=fixture(2,'clear')
        self.first=case.start
        net=case.scene.net
        profile=Profile.parse(style,'0','hoon' if style!='22' else '0','1')
        road,_=select(net,self.first,profile.cruise)
        self.calls=[]
        def submit(fn,*args):
            self.calls.append(fn.__name__)
            future=Future()
            future.set_result(fn(*args))
            return future
        return Trip(road,profile,None,net,SimpleNamespace(submit=submit),
                    None,sensor=Sensor(case.scene,[]))

    def step(self,p,seq,**values):
        s=replace(self.first,seq=seq,t=seq/30,**values)
        return p.tick(s,self.first,p.sensor.observe(s),s.t)

    def test_no_power_until_stationary_survey_and_new_route(self):
        p=self.trip()
        failed=p.driver
        self.assertEqual(self.step(p,1,vx=15,vy=-7.1),(0,0,.72,0,'skid-stop'))
        self.assertEqual(failed.abort,'slip')
        self.assertEqual(self.step(p,2,vx=5)[1],0)
        for n in range(3,20):
            self.assertEqual(self.step(p,n,x=10),(0,0,0,1,'arrest'))
        self.assertFalse(self.calls)
        for n in range(20,24):
            self.assertEqual(self.step(p,n,x=10)[1],0)
            if failed is not p.driver and p.driver:
                break
        self.assertEqual(self.calls,['search_area','select'])
        self.assertIsNot(failed,p.driver)
        self.assertEqual(p.driver.road.goal,complex(self.first.gx,self.first.gy))
        self.assertFalse(p.completed)
        self.assertEqual(self.step(p,25,x=10,vx=13,vy=7)[-1],'fail-stop')

    def test_no_recovery_when_authority_or_pose_is_unsuitable(self):
        for style,changes in [('22',{}),('37',dict(hp=40)),('37',dict(vx=30,vy=-16)),
                              ('37',dict(air=1)),('37',dict(gx=10))]:
            p=self.trip(style)
            result=self.step(p,1,**(dict(vx=15,vy=-7.1)|changes))
            self.assertEqual(result[1],0)
            self.assertFalse(p.skid_attempted)
        p=self.trip()
        self.step(p,1,vx=15,vy=-7.1)
        with self.assertRaisesRegex(ValueError,'unsafe recovery'):
            for n in range(2,24):
                self.step(p,n,gx=self.first.gx+1)
        self.assertEqual(self.calls,[])
