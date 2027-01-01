"""A distant sibling is a departure proposal, never a new network link."""
from concurrent.futures import Future
from dataclasses import replace
from math import sin, pi
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from engine import Network, Profile, Trip, prepare, select, short_launch
from scenarios import start
from sensors import Sensor
from test_route_retry import street


def fixture(miss=0):
    # Native detour and a shorter sibling share a single terminal lane.
    bypass=[40+430*i/200+1j*(970*sin(pi*i/200)**2-8*i/200) for i in range(201)]
    lanes=[street(1,[0,40],outgoing=[3]),street(2,[-8j,40-8j],outgoing=[4]),
           street(3,bypass,incoming=[1],outgoing=[5]),
           street(4,[40-8j,470-8j],incoming=[2],outgoing=[5]),
           street(5,[470-8j,650-8j],incoming=[3,4])]
    for lane in lanes[:2]:
        lane['group']=3
    net=Network(lanes)
    s=start(10+0j,7,1+0j,520-1j*(8+miss),7)
    return net,s


def sensor(ground=lambda p,z:7.):
    return Sensor(SimpleNamespace(surveys=(),ground=ground,
                                  strip=lambda q,f,z:[(7.,0.)]*9),[])


class MeasuredLaunch(TestCase):
    profile=Profile(37,False,False,True)

    def launch(self,net,s):
        source=sensor()
        return prepare(net,s,self.profile,lambda ports:source.survey(s,ports),
                       lambda:True,lambda:s)

    def test_direct_and_existing_access_only_share_exact_terminal(self):
        for miss in (0.,6.2):
            net,s=fixture(miss)
            links=list(net.next[1])
            old,base=select(net,s,37)
            road,record,entry=self.launch(net,s)
            self.assertIsNone(road)
            self.assertEqual(record['lane'],2)
            self.assertEqual(record['access'],bool(miss))
            self.assertEqual(record['pin'],base['pin'])
            self.assertTrue(all(sign==1 for sign,_ in record['entry']))
            self.assertLessEqual(len(record['entry']),10)
            proof=entry.short_launch
            route,plan=select(net,proof.target,37)
            self.assertTrue(proof.accepts(route,plan))
            self.assertEqual(plan['parts'][-1],base['parts'][-1])
            self.assertAlmostEqual(plan['miss'],miss)
            self.assertLess(route.end+650,old.end)
            self.assertEqual(net.next[1],links)
            for change in (dict(pin=[1,2,3]),dict(access=not bool(miss)),
                           dict(miss=miss+.01),dict(parts=plan['parts'][:-1])):
                self.assertFalse(proof.accepts(route,dict(plan,**change)))

    def test_blocked_or_inconclusive_keeps_original(self):
        net,s=fixture()
        old,plan=select(net,s,37)
        def attempt(capture,parked=lambda:True,current=lambda:s):
            return short_launch(net,s,self.profile,old,plan,capture,parked,current)
        blocked=sensor(lambda p,z:-999 if -5<p.imag<-3 else 7.)
        self.assertIsNone(attempt(lambda ports:blocked.survey(s,ports)))
        def fail(ports):
            raise ValueError('incomplete departure area')
        self.assertIsNone(attempt(fail))
        with patch('engine.turnaround',return_value=([(-1,0,[(0j,1)]*4)],2)):
            self.assertIsNone(attempt(lambda ports:object()))
        with self.assertRaisesRegex(ValueError,'cancelled'):
            attempt(self.fail,lambda:False)
        def cancel(ports):
            raise ValueError('departure cancelled')
        with self.assertRaisesRegex(ValueError,'cancelled'):
            attempt(cancel)
        with self.assertRaisesRegex(ValueError,'invalidated'):
            attempt(fail,current=lambda:replace(s,x=s.x+.16))

    def test_no_survey_for_wrong_class_direction_or_short_trip(self):
        net,s=fixture()
        route,plan=select(net,s,37)
        def check(car=s,profile=self.profile):
            self.assertIsNone(short_launch(net,car,profile,route,plan,self.fail,
                                           self.fail,self.fail))
        check(profile=replace(self.profile,bike=True))
        check(profile=replace(self.profile,cruise=22))
        check(replace(s,vx=.2))
        check(replace(s,fx=-1))
        net.lanes[2].group=5
        check()
        net.lanes[2].group=3
        route.end=1200
        check()

    def test_after_motion_reselect_from_actual_settled_pose(self):
        from physics import Vehicle
        net,s=fixture(6.2)
        _,_,entry=self.launch(net,s)
        proof=entry.short_launch
        posted=[]
        def submit(fn,*args):
            posted.append(args[1])
            future=Future()
            future.set_result(fn(*args))
            return future
        observer=sensor()
        trip=Trip(None,self.profile,None,net,SimpleNamespace(submit=submit),None,entry,observer)
        with self.assertRaisesRegex(ValueError,'invalidated'):
            trip(replace(s,fy=.8,fx=.6),s,[])
        vehicle=Vehicle(s)
        now=s
        for _ in range(330):
            cmd=trip.tick(now,s,observer.observe(now),now.t)
            if trip.driver:
                break
            now=vehicle.step(cmd[:4],1/30)
        self.assertTrue(trip.launch_started)
        self.assertTrue(proof.landed(now))
        self.assertFalse(proof.landed(replace(now,x=now.x+2)))
        self.assertFalse(proof.landed(replace(now,gx=now.gx+1)))
        self.assertFalse(proof.landed(replace(now,vx=.2)))
        self.assertEqual(posted,[now])
        self.assertIsNone(trip.launch)
        self.assertTrue(trip.driver.road.access)
        self.assertEqual(trip.driver.road.goal,complex(s.gx,s.gy))


def near_split(side=1):
    # Short sibling, then a shared-deck straight junction. The original
    # route is over twice the direct distance but below 2.5 times it.
    shift=5j*side
    bypass=[40+610*i/200+1j*side*630*sin(pi*i/200)**2+shift*i/200 for i in range(201)]
    lanes=[street(1,[0,40],outgoing=[3]),street(2,[shift,40+shift],outgoing=[4]),
           street(3,bypass,incoming=[1],outgoing=[5]),
           street(4,[40+shift,650+shift],incoming=[2],outgoing=[5],flags=49),
           street(5,[650+shift,810+shift],incoming=[3,4])]
    for lane in lanes[:2]:
        lane['group']=3
    return Network(lanes),start(26.6+0j,7,1+0j,710+shift,7)


class ShortSplit(TestCase):
    profile=Profile(37,False,False,True)

    def test_survey_replay_must_select_the_same_junction_after_stopping(self):
        for side in (-1,1):
            net,s=near_split(side)
            old,base=select(net,s,37)
            self.assertTrue(2*abs(old.goal-s.x)<old.end<2.5*abs(old.goal-s.x))
            source=sensor()
            road,record,entry=prepare(net,s,self.profile,lambda ports:source.survey(s,ports),
                                      lambda:True,lambda:s)
            self.assertIsNone(road)
            self.assertTrue(all(d==1 for d,_ in record['entry']))
            proof=entry.short_launch
            self.assertEqual(proof.connector[0],4)
            self.assertLess(proof.target.x,40)
            new,plan=select(net,proof.target,37)
            self.assertTrue(proof.accepts(new,plan))
            self.assertEqual(plan['parts'][-1],base['parts'][-1])
            other=[plan['parts'][0],(8,0.,61.),*plan['parts'][2:]]
            self.assertFalse(proof.accepts(new,dict(plan,parts=other)))

    def test_keep_original_without_a_straight_runout(self):
        for reason in ('height','bend','distance','unlinked','narrow','johnny','missing'):
            net,s=near_split()
            if reason=='distance':s=replace(s,x=27.4)
            old,base=select(net,s,37)
            arm=net.lanes[4]
            profile=self.profile
            if reason=='height':arm.z[0]+=.4
            if reason=='bend':arm.p[-1]+=130j
            if reason=='unlinked':arm.incoming.clear()
            if reason=='narrow':arm.width=3
            if reason=='johnny':profile=replace(profile,cruise=29)
            capture=self.fail
            if reason=='missing':
                source=sensor(lambda p,z:-999 if 2<p.imag<4 else 7.)
                capture=lambda ports:source.survey(s,ports)
            self.assertIsNone(short_launch(net,s,profile,old,base,capture,lambda:True,lambda:s),
                              reason)
