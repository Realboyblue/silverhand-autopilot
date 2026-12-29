"""Brake on a new obstruction. Discard an untravelled escape arc."""
from dataclasses import replace
from unittest.mock import patch
import unittest

from engine import Pilot
from scenarios import fixture
from routes import select
from engine import Trip
from style import Profile


class ParkedHandoff(unittest.TestCase):
    def setUp(self):
        self.trip=Trip(None,Profile(37,False,True,True),None,None,None,None)
        s=fixture(2,'clear').start
        self.start=replace(s,x=s.gx,y=s.gy)
        self.arrival=(0,0,0,0,'arrived')

    def test_reset_at_last_station_needs_no_forward_trajectory(self):
        from corridor import Row
        case=fixture(2,'clear')
        road,_=select(case.scene.net,case.start,29)
        p,f=road.p[-1],road.f[-1]
        for supported in (False,True):
            driver=Pilot(road,road.end,29)
            driver.i=road.end
            source=replace(case.start,x=p.real,y=p.imag,fx=f.real,fy=f.imag)
            driver.invalidate(source)
            c=driver.c
            with patch.object(c,'update',return_value=True):
                for seq in range(1,18):
                    s=replace(source,t=.04*seq,seq=seq)
                    c.ready=c.last_scan=c.world.seq=seq
                    c.world.stamp=s.t
                    z=road.deck[-1] if supported else -997
                    c.rows[road.end]=Row(road.end,s.t,[(z,0)]*18)
                    if seq>=16:
                        c.terminal={j:Row(j,s.t,[(z,0)]*18) for j in range(-8,9)}
                    result=driver.control(s,source,[seq]+[100.]*32)
                    self.assertEqual(result[:3],(0,0,0))
                    if seq<=15:
                        self.assertEqual(result[3],1)
                self.assertEqual(result[-1],'arrived' if supported else 'sense')

    def test_no_neutral_at_steep_stop_or_during_creep(self):
        for grade,bike in ((-.21,False),(.14,False),(-.2,True)):
            self.setUp()
            self.trip.profile=replace(self.trip.profile,bike=bike)
            s=replace(self.start,fz=grade,vx=.103)
            with patch.object(Trip,'__call__',return_value=self.arrival) as drive:
                self.assertEqual(self.trip.tick(s,s,[],8),(0,0,0,1,'hill-hold'))
                self.assertEqual(self.trip.event,'slope')
                self.assertIsNotNone(self.trip.physical_stop)
                self.trip.park_interrupted()
                self.assertEqual(self.trip.tick(replace(s,fz=0.,vx=0.),s,[],660),(0,0,0,1,'hill-hold'))
                self.assertFalse(self.trip.completed)
                drive.assert_called_once()

    def test_all_vehicles_require_acknowledged_neutral_even_after_pin_loss(self):
        for bike in (True,False):
            for lost in (True,False):
                self.setUp()
                self.trip.profile=replace(self.trip.profile,bike=bike)
                start=self.start
                sample=replace(start,gx=0,gy=0,gz=0) if lost else start
                with patch.object(Trip,'__call__',return_value=self.arrival):
                    for i in range(15):
                        s=replace(sample,t=i*.05,seq=i+1)
                        cmd=self.trip.tick(s,start,[],s.t)
                        self.assertEqual(cmd,(0,0,0,0,'arrived' if s.t>=.65 else 'check-park'))
                        self.assertFalse(self.trip.completed)
                        self.assertTrue(self.trip.park_ack(s))
                        if cmd[-1]=='arrived':
                            break
                self.assertTrue(self.trip.completed)

    def test_reapply_on_neutral_roll_or_gate_loss(self):
        for change in ({'vx':.05},{'x':self.start.x+.041},{'z':self.start.gz+2.01}):
            self.setUp()
            s=replace(self.start,fz=.205)
            with patch.object(Trip,'__call__',return_value=self.arrival):
                self.assertEqual(self.trip.tick(s,s,[],3)[-1],'check-park')
                self.trip.park_ack(s)
                self.assertEqual(self.trip.tick(replace(s,seq=2,t=.03,**change),s,[],3.03),
                                 (0,0,0,1,'hill-hold'))
                self.assertFalse(self.trip.completed)
                self.assertIsNone(self.trip.neutral_since)

    def test_interruption_no_ack_and_stale_echo_invalidate_duration(self):
        for i in range(20):
            s=replace(self.start,t=.05*i,seq=i)
            self.assertEqual(self.trip.handoff(s,self.arrival)[-1],'check-park')
        self.assertFalse(self.trip.park_ack(replace(s,seq=1)))
        for i in range(20,33):
            s=replace(self.start,t=.05*i,seq=i)
            self.assertEqual(self.trip.handoff(s,self.arrival)[-1],'check-park')
            self.assertTrue(self.trip.park_ack(s))
        for t in (2.,2.8):
            s=replace(s,t=t,seq=s.seq+1)
            self.assertEqual(self.trip.handoff(s,self.arrival)[-1],'check-park')
            self.assertTrue(self.trip.park_ack(s))
            self.assertEqual(self.trip.neutral_since,t)
        self.trip.park_interrupted()
        self.assertIsNone(self.trip.neutral_since)
        self.assertFalse(self.trip.completed)

    def test_final_tour_has_no_authorized_pad_goal(self):
        self.trip.touring=self.start
        self.assertEqual(self.trip.handoff(self.start,self.arrival),(0,0,0,1,'hill-hold'))


class InterruptedRetreat(unittest.TestCase):
    def setUp(self):
        case=fixture(2,'clear')
        self.start=case.start
        road,_=select(case.scene.net,self.start,29)
        self.driver=Pilot(road,road.end,29)
        self.driver.retreat=road.p[0],road.f[0],0.
        self.driver.progress=self.driver.start=.01
        self.driver.planner.retries=1
        self.driver.escape=object()
        self.driver.why='back'
        self.driver.c.world.tracks.clear()
        self.scan=[1]+[100.]*31+[4.]

    def settle(self,d):
        driver=self.driver
        anchor,f,_=driver.retreat
        p=anchor-d*f
        car=replace(self.start,x=p.real,y=p.imag,fx=f.real,fy=f.imag,t=.1,seq=4)
        self.assertEqual(driver.backing(car,self.scan,p,f),(0,0,0,1,'settle'))
        self.rest=replace(car,t=.75,seq=20)
        return driver.backing(self.rest,self.scan,p,f)

    def test_no_reuse_and_wait_for_both_inputs(self):
        p=self.driver
        self.assertEqual(self.settle(.07),(0,0,0,1,'replan'))
        self.assertIsNone(p.planner.best)
        self.assertIsNone(p.escape)
        self.assertEqual(p.planner.retries,1)
        self.assertEqual(p.progress,.01)
        p.c.ready=21
        p.c.last_scan=20
        p.c.world.stamp=.75
        p.c.world.seq=20
        with patch.object(p.c,'update',return_value=False), patch.object(p.planner,'plan') as plan:
            for i in range(21,24):
                if i==22:
                    p.c.last_scan=21
                s=replace(self.rest,t=.75+.03*(i-20),seq=i)
                self.assertEqual(p.control(s,self.start,self.scan),(0,0,0,1,'resense'))
            plan.assert_not_called()

    def test_completed_motion_and_limits(self):
        expected=self.driver.escape
        self.settle(2.3)
        self.assertIs(self.driver.planner.best,expected)
        self.assertIsNone(self.driver.reobserve)

    def test_unexpected_motion_remains_a_failure(self):
        with self.assertRaisesRegex(ValueError,'retreat incomplete'):
            self.settle(-.25)

    def curved_stop(self,side=.246,turn=-.181,clear=True):
        from cmath import exp
        p=self.driver
        p.reverse_k=.09
        origin,axis,_=p.retreat
        pos=origin-axis*complex(2.493,side)
        f=axis*exp(1j*turn)
        car=replace(self.start,x=pos.real,y=pos.imag,fx=f.real,fy=f.imag,t=.1,seq=4)
        if clear:
            self.scan[-1]=100.
        self.assertEqual(p.backing(car,self.scan,pos,f),(0,0,0,1,'settle'))
        return p.backing(replace(car,t=.75,seq=20),self.scan,pos,f)

    def test_survey_after_curved_stop(self):
        self.assertEqual(self.curved_stop(),(0,0,0,1,'replan'))
        self.assertEqual(self.driver.reobserve,(20,.75))
        self.assertIsNone(self.driver.planner.best)
        self.assertIsNone(self.driver.escape)
        self.assertEqual(self.driver.planner.retries,1)
        self.assertEqual(self.driver.progress,.01)

    def test_curved_miss_requires_measured_clearance(self):
        for kwargs in (dict(clear=False),dict(side=.32),dict(turn=-.45)):
            with self.subTest(kwargs=kwargs), self.assertRaisesRegex(ValueError,'retreat incomplete'):
                self.setUp()
                self.curved_stop(**kwargs)

    def test_parked_veto_survives_hitch_and_requires_same_passing_actor(self):
        from cmath import exp
        from traffic import Actor
        d=self.driver
        origin,axis,_=d.retreat
        pos=origin-axis*complex(2.493,.246)
        f=axis*exp(-.181j)
        car=replace(self.start,x=pos.real,y=pos.imag,fx=f.real,fy=f.imag,t=1.,seq=25)
        actor=Actor(pos-13*f,13*f,f,car.z,False,.75,.2)
        d.c.world.tracks['passing']=actor
        d.c.world.observed={'passing'}
        self.assertEqual(self.curved_stop(clear=False),(0,0,0,1,'settle'))
        d.invalidate(car)
        self.assertIsNotNone(d.rear_wait)
        self.assertIsNone(d.escape)
        self.assertIsNone(d.retreat)
        self.scan[0]=30
        self.scan[-1]=100.
        d.c.world.seq=30
        d.c.world.observed=set()
        car=replace(car,seq=30,t=1.28)
        self.assertEqual(d.rear_clearance(car,self.scan,pos,f),(0,0,0,1,'settle'))
        with self.assertRaisesRegex(ValueError,'retreat incomplete'):
            d.rear_clearance(replace(car,t=4.6),self.scan,pos,f)
        d.c.world.observed={'passing'}
        d.c.world.tracks['passing']=replace(actor,pos=pos+6j*f,stamp=car.t)
        self.scan[-1]=5.95
        self.assertEqual(d.rear_clearance(car,self.scan,pos,f),(0,0,0,1,'settle'))
        self.scan[-1]=100.
        self.assertEqual(d.rear_clearance(car,self.scan,pos,f),(0,0,0,1,'replan'))
        self.assertIsNone(d.rear_wait)
        self.assertEqual(d.reobserve,(30,1.28))

    def test_passing_rear_vehicle_after_curved_stop(self):
        from cmath import exp
        for clears in (False,True):
            self.setUp()
            self.scan[-1]=8.26
            self.assertEqual(self.curved_stop(clear=False),(0,0,0,1,'settle'))
            driver=self.driver
            origin,axis,_=driver.retreat
            pos=origin-axis*complex(2.493,.246)
            f=axis*exp(-.181j)
            car=replace(self.start,x=pos.real,y=pos.imag,fx=f.real,fy=f.imag,
                        t=1.31 if clears else 4.6,seq=34)
            self.scan[0]=34
            if not clears:
                with self.assertRaisesRegex(ValueError,'retreat incomplete'):
                    driver.backing(car,self.scan,pos,f)
                continue
            self.scan[-1]=100.
            self.assertEqual(driver.backing(car,self.scan,pos,f),(0,0,0,1,'replan'))
            self.assertIsNone(driver.escape)
            self.assertEqual(driver.reobserve,(34,1.31))


class EntryGap(unittest.TestCase):
    def test_project_again_only_with_post_gap_rays_and_actors(self):
        from departure import Departure, arc
        from types import SimpleNamespace
        s=fixture(2,'clear').start
        p=complex(s.x,s.y)
        f=complex(s.fx,s.fy)
        tile=SimpleNamespace(room=lambda q:5.,height=lambda q:s.z-.38)
        for sign in (-1,1):
            entry=Departure(tile,s,[(sign,0,[arc(p,f,sign*i*.5,0) for i in range(1,12)])],True)
            sensor=SimpleNamespace(world='')
            trip=Trip(None,Profile(37,True,True,True),None,None,None,None,entry=entry,sensor=sensor)
            trip.interrupt(s)
            new=replace(s,t=s.t+.04,seq=s.seq+1)
            scan=[s.seq-1]+[100.]*32
            self.assertEqual(entry.step(new,scan),(0,0,0,1,'entry-sense'))
            scan[0]=s.seq
            def world(seq):
                return ' '.join(map(str,[seq,s.t,s.x,s.y,s.z,s.fx,s.fy,0]+[0]*15))
            sensor.world=world(s.seq-1)
            self.assertEqual(entry.step(new,scan)[-1],'entry-sense')
            sensor.world=world(s.seq)
            self.assertEqual(entry.step(new,scan)[-1],'entry')
            trip.interrupt(new)
            sensor.world=world(new.seq)
            scan[0]=new.seq
            with patch.object(tile,'room',return_value=0), patch('departure.supported_wheels',return_value=False):
                with self.assertRaisesRegex(ValueError,'departure tracking'):
                    entry.step(replace(new,seq=new.seq+1,t=new.t+.04),scan)


class LandingVerification(unittest.TestCase):
    def test_car_unload_only_allows_stationary_survey(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        s=replace(fixture(2,'clear').start,t=10,seq=201,vx=26,vy=0,fx=1,fy=0)
        def trial(curve=0.,**kwargs):
            trip=Trip(None,Profile(29,False,True,True),None,None,None,None)
            trip.driver=SimpleNamespace(road=SimpleNamespace(k=[curve]*201),i=0,end=200,
                                        abort=None,retreat=None,invalidate=Mock())
            trip.last_pose=s
            trip.inspect=Mock(return_value=(0,0,0,1,'survey'))
            air=replace(s,t=10.04,seq=202,air=1)
            out=trip.tick(replace(air,**kwargs),s,[],1)
            self.assertEqual(out[1],0)
            return trip,out
        trip,out=trial()
        self.assertEqual(out[-1],'arrest')
        for seq,t,v in [(203,10.08,26),(204,10.12,25.8),(300,13.2,0),*[(300+i,13.2+.03*i,0) for i in range(1,20)]]:
            out=trip.tick(replace(s,t=t,seq=seq,vx=v,air=int(seq==203)),s,[],t-9)
            self.assertEqual(out[-1],'survey' if seq==319 else 'arrest')
        trip.inspect.assert_called_once()
        for changes in [dict(hp=99),dict(vx=24),dict(vz=1.7),dict(curve=.01),
                        dict(vy=1.),dict(seq=203),dict(fz=.08)]:
            self.assertEqual(trial(**changes)[1][-1],'stopping')
        trip,_=trial()
        self.assertEqual(trip.tick(replace(s,t=10.17,seq=203),s,[],1.17)[-1],'stopping')


class QueueRelease(unittest.TestCase):
    def setUp(self):
        case=fixture(2,"clear")
        self.start=case.start
        road,_=select(case.scene.net,self.start,29)
        self.driver=Pilot(road,road.end,29)

    def test_powered_release_completes_progress_without_renewing_budget(self):
        p=self.driver
        p.progress=0.
        start=replace(self.start,fx=1.,fy=0.,vx=1.8,gas=.46,t=34.9)
        p.check_progress(start,0)
        p.check_progress(replace(start,t=35.02,gas=0.),0)
        p.check_progress(replace(start,t=37.99),3)
        with self.assertRaisesRegex(ValueError,'no net progress'):
            p.check_progress(replace(start,t=38.01),3)
        p.check_progress(replace(start,t=38.02),4)
        self.assertFalse(p.clearing)
        self.assertEqual(p.progress,38.02)

    def test_shunt_unpowered_and_stationary_are_not_progress(self):
        for gas,v in ((0,5.3),(1,0.),(1,-1.)):
            p=self.driver
            p.progress=0.
            s=replace(self.start,t=34.9,gas=gas,vx=v,fx=1.,fy=0.)
            p.check_progress(s,0)
            with self.assertRaisesRegex(ValueError,'no net progress'):
                p.check_progress(replace(s,t=35.01),0)

    def test_observed_queue_is_bounded_and_cannot_renew_on_missing_actor(self):
        from traffic import Actor
        p=self.driver
        p.why='body'
        p.progress=0.
        s=replace(self.start,x=0.,y=0.,fx=1.,fy=0.,vx=0.,vy=0.,t=35.1)
        a=Actor(7-2.4j,0,1,s.z,False,35.0,.1)
        b=replace(a,pos=15-3j)
        w=p.c.world
        w.tracks={'a':a,'b':b}
        w.observed={'a','b'}
        self.assertTrue(p.signal_queue(s))
        for t in (35.1,36,37):
            a.stamp=b.stamp=t
            p.check_progress(replace(s,t=t),0)
        w.observed={'a'}
        self.assertFalse(p.signal_queue(replace(s,t=37.1)))
        with self.assertRaisesRegex(ValueError,'no net progress'):
            p.check_progress(replace(s,t=39.5),0)
        w.observed={'a','b'}
        a.stamp=b.stamp=60.1
        with self.assertRaisesRegex(ValueError,'no net progress'):
            p.check_progress(replace(s,t=60.1),0)

    def test_adjacent_queue_cut_in_cost_is_not_a_lane_veto(self):
        from lattice import closing_limit
        from traffic import Actor
        s=replace(self.start,x=0.,y=0.,fx=1.,fy=0.,t=2.)
        for sign in (1,-1):
            a=Actor(17+sign*4.3j,0,1,s.z,False,2.,.2)
            b=replace(a,pos=32+sign*3.5j)
            def cap(*actors):
                return closing_limit(s,actors,6.,5.,.27)
            self.assertEqual(cap(a,b),10.)
            self.assertEqual(cap(a),float('inf'))
            self.assertEqual(cap(a,replace(b,height=s.z+4)),float('inf'))
            self.assertEqual(cap(replace(a,pos=9+sign*4j,velocity=3-1j*sign),b),float('inf'))
            self.assertLess(cap(replace(a,pos=9+sign*4j,velocity=3-1j*sign),
                                replace(b,pos=23+sign*3.5j)),5.)

class PassingLocalization(unittest.TestCase):
    def test_wide_hitch_keeps_only_bounded_same_side_projection(self):
        from types import SimpleNamespace
        from lattice import Curve
        from network import reference
        from bends import start
        for y,age,heading,accepted in ((5.35,.13,1,True),(-5.35,.13,1,False),
                                       (6.2,.13,1,False),(5.35,.13,-1,False),
                                       (5.35,.76,1,False)):
            with self.subTest(y=y,age=age,heading=heading):
                r=reference([(0j,0,1),(240+0j,0,1)],240,29)
                p=Pilot(r,r.end,29)
                p.i=40
                p.last=replace(start(40+5.25j,0,1+0j,240,0),vx=18,t=1.,seq=30)
                p.planner.best=SimpleNamespace(curve=Curve(40,5.25,0,3.65,30,2))
                frame=replace(p.last,seq=31,t=1.13,dt=.13,x=42,y=y,fx=heading)
                p.invalidate(frame)
                self.assertIsNone(p.planner.best)
                frame=replace(frame,t=1+age,dt=.04)
                if accepted:
                    cmd=p.control(frame,frame,[30]+[100.]*32)
                    self.assertEqual((cmd[0],cmd[1],cmd[-1]),(0,0,'resense'))
                    self.assertGreater(cmd[2],0)
                else:
                    with self.assertRaisesRegex(ValueError,'lost reference'):
                        p.control(frame,frame,[30]+[100.]*32)
