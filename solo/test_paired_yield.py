"""Full Send may yield longitudinally for a paired stop. All original proofs still apply."""
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from engine import Profile,Trip
from lattice import Curve,Option
from network import reference
from physics import Vehicle
from scenarios import start
from sensors import Body,Sensor,overlap
from terminal import evidence


class PairedYield(TestCase):
    def approach(self,side=1,dist=72,v=26.1,advance=.2,u=22.4,offset=2.71,
                 commitment=None,trailer=0,mode=37,bike=False):
        road=reference([(0j,0,1),(164+0j,0,1)],162+5j*side,mode)
        road.stop_bound=1.25
        road.opposing={}
        pose=start(complex(162-dist,-offset*side),0,1+0j,road.goal,0.,bike)
        first=replace(pose,vx=v,gear=4)
        bodies=[Body(1,complex(first.x+advance,1.45*side),1,.42,speed=u,velocity=u+0j)]
        if trailer:
            bodies.append(Body(2,complex(first.x-trailer,1.4*side),1,.42,speed=14.5,velocity=14.5+0j))
        scene=SimpleNamespace(ground=lambda *_:0.,strip=lambda *_:[(0.,0.)]*9)
        sensor=Sensor(scene,bodies)
        sensor.passing_survey=True
        profile=Profile.parse(str(mode),str(int(bike)),'hoon' if mode==37 and not bike else '0','1')
        self.worker=Mock()
        self.trip=Trip(road,profile,None,None,self.worker,None,sensor=sensor)
        p=self.trip.driver
        p.i=p.station=round(first.x)
        planner=p.planner
        if commitment:
            if commitment=='apex':
                curve=Curve(p.i-26,0.,0.,first.y,26,0,p.i,29)
            else:
                curve=Curve(p.i-10,first.y,0,first.y,10,0)
                planner.waiting={'1':p.i-5}
            planner.best=Option(curve,dist,27.,0.,'range',.01,10.)
        # Fill the rolling road survey before starting vehicle dynamics.
        for j in range(6):
            s=replace(first,t=.04*j,seq=j,dt=.04)
            scan=sensor.observe(s)
            p.c.update(s,p.i,scan)
        self.first,self.s,self.scan=first,s,scan
        self.bodies,self.sensor=bodies,sensor
        self.p,self.planner,self.w=p,planner,p.c.world
        self.i=p.i

    def limit(self):
        return self.planner.paired_yield(self.s,self.i,self.s.y)

    def test_alongside_and_trailing_overlap_both_sides(self):
        for side in (-1,1):
            for dist,v,advance,u,offset in ((118,20.2,.1,18.3,2.675),(90,25.4,.5,22.3,2.733),
                                            (72,26.1,.2,22.4,2.71),(54,25.3,-5.6,22.3,2.586)):
                self.approach(side,dist,v,advance,u,offset)
                self.assertLess(self.limit(),u)
                self.assertGreater(self.limit(),0)

    def test_only_current_neighbour_on_the_target_side(self):
        self.approach()
        actor=self.w.tracks['1']
        for changes in (dict(stamp=actor.stamp-.04),dict(height=4.),dict(heading=-1),
                        dict(velocity=22+3j),dict(velocity=0),dict(police=True),dict(pedestrian=True),
                        dict(ordinary_car=False),dict(pos=actor.pos-8j),dict(pos=actor.pos-11),
                        dict(pos=actor.pos+16)):
            self.w.tracks['1']=replace(actor,**changes)
            self.assertEqual(self.limit(),float('inf'),changes)
        self.w.tracks['1']=actor
        self.w.observed.clear()
        self.assertEqual(self.limit(),float('inf'))
        self.w.observed.add('1')
        self.s=replace(self.s,t=self.s.t+.2)
        self.assertEqual(self.limit(),float('inf'))
        self.w.tracks.clear()
        self.assertEqual(self.limit(),float('inf'))

    def test_unrelated_trips_and_closing_rear_do_not_yield(self):
        for options in (dict(mode=22),dict(mode=29),dict(bike=True),dict(dist=130),
                        dict(dist=10),dict(offset=.4),dict(trailer=22)):
            self.approach(**options)
            self.assertEqual(self.limit(),float('inf'),options)
        self.approach()
        actor=self.w.tracks['1']
        self.w.tracks['2']=replace(actor,pos=complex(self.s.x-18,self.s.y))
        self.assertEqual(self.limit(),float('inf'))
        del self.w.tracks['2']
        self.p.road.stop_bound=None
        self.p.road.kerb_bound=1.25
        self.assertEqual(self.limit(),float('inf'))

    def test_cannot_release_a_reservation_or_start_a_competing_pass(self):
        self.approach(commitment='pass')
        planner=self.planner
        planner.reservations['1']=self.w.tracks['1']
        old=planner.best
        self.assertLess(self.limit(),self.s.planar)
        self.assertIs(planner.best,old)
        self.assertEqual(planner.waiting,{'1':self.i-5})
        self.assertEqual(planner.reservations,self.w.tracks)
        planner.waiting={'2':self.i}
        self.assertEqual(self.limit(),float('inf'))
        planner.waiting.clear()
        planner.resume_pass=({'1'},-1,self.s.t+.5)
        self.assertEqual(self.limit(),float('inf'))
        planner.resume_pass=None
        planner.merge_intent=(1,self.i+12,self.s.t+.5,frozenset({'1'}))
        self.assertEqual(self.limit(),float('inf'))

    def test_second_car_must_be_closing_in_the_target_corridor(self):
        for side in (-1,1):
            self.approach(side,dist=87,v=10,advance=-16,u=15)
            self.assertLess(self.limit(),self.s.planar)
            other=self.w.tracks['1']
            for changes in (dict(velocity=11+0j),dict(velocity=7+0j),
                            dict(pos=other.pos-15),dict(pos=other.pos+4j*side)):
                self.w.tracks['1']=replace(other,**changes)
                self.assertEqual(self.limit(),float('inf'),changes)
            self.w.tracks['1']=other
            self.w.tracks['2']=replace(other,pos=complex(self.s.x-13,self.s.y))
            self.assertEqual(self.limit(),float('inf'))

    def drive(self,dt=.04,*,intervals=None):
        car=Vehicle(self.first)
        car.state=s=self.s
        scan=self.scan
        trip=self.trip
        goal=self.p.road.goal
        while s.t<18:
            cmd=trip.tick(s,self.first,scan,s.t)
            self.assertEqual(self.p.road.goal,goal)
            if cmd[-1] in ('check-park','arrived'):
                self.assertEqual(cmd[:4],(0,0,0,0))
                self.assertIsNotNone(trip.physical_stop)
                self.assertLess(s.planar,.05)
                self.assertLessEqual(abs(complex(s.x,s.y)-goal),4.)
                if trip.neutral_since is None:
                    # A hitch replaces the planner and discards its old
                    # commitment. Inspect the owner of this decision.
                    proof=evidence(self.p.c,s,self.first,self.p.planner.waiting)
                    self.assertTrue(proof['same_deck'],proof)
                self.assertFalse(trip.completed)
                self.assertTrue(trip.park_ack(s))
            if trip.pending or trip.completed:
                return s
            if intervals is not None:
                dt=next(intervals)
            s=car.step(cmd[:4],dt)
            for body in self.bodies:
                body.advance(s.t,dt)
                self.assertFalse(overlap(complex(s.x,s.y),complex(s.fx,s.fy),2.5,1.04,body))
            scan=self.sensor.observe(s)
        self.fail('approach did not resolve')

    def test_end_to_end_mirrored_apex_reserved_and_two_car_approaches(self):
        for side in (-1,1):
            for args in ((72,26.1,.2,22.4,2.71,'apex'),(72,26.1,.2,22.4,2.71,'pass'),
                         (90,25.4,.5,22.3,2.733,'pass'),(118,20.2,.1,18.3,2.675,None,22),
                         (80,25.3,-5.6,22.3,2.586)):
                with self.subTest(side=side,args=args):
                    self.approach(side,*args)
                    s=self.drive()
                    self.assertTrue(self.trip.completed)
                    self.assertGreaterEqual(s.t-self.trip.neutral_since,.65)
                    self.assertLess(abs(s.x-162),.3)
                    self.assertGreaterEqual(side*s.y,1.)
                    self.assertFalse(self.p.planner.waiting)
                    self.worker.submit.assert_not_called()

    def test_late_overlap_cannot_turn_a_miss_into_arrival(self):
        self.approach(1,54,25.3,-5.6,22.3,2.586)
        s=self.drive()
        self.assertGreater(abs(complex(s.x,s.y)-self.p.road.goal),4.)
        self.assertIsNone(self.trip.physical_stop)
        self.assertFalse(self.trip.completed)
        self.assertTrue(self.trip.pending)

    def test_slot_and_second_vehicle_at_irregular_frame_times(self):
        # The car and all actors advance on the same clock, including
        # the hitch that invalidates the old lateral trajectory.
        periods=(.052,.047,.056,.061,.053)
        for args in ((103,22.7,2.,22.3,2.70),(118,20.2,.1,18.3,2.675,None,22)):
            for side in (-1,1):
                with self.subTest(side=side,args=args):
                    self.approach(side,*args)
                    schedule=(.16 if j==10 else periods[j%len(periods)] for j in range(550))
                    self.drive(intervals=schedule)
                    self.assertIsNot(self.p.planner,self.planner)
                    self.assertTrue(self.trip.completed)
                    self.worker.submit.assert_not_called()

    def test_line_up_behind_a_slow_lead_without_passing_it(self):
        for side in (-1,1):
            for speed,advance,lead,dt in ((11,33,5,.041),(15,33,5,.054),(11,40,3,.054)):
                with self.subTest(side=side,speed=speed,dt=dt):
                    self.approach(side,47,speed,advance,lead,0)
                    self.sensor.full_send_car=True
                    option=self.planner.plan(self.s,self.i,0.,0.,0.)
                    self.assertEqual(option.reason,'body')
                    self.assertTrue(option.curve.parking_line(self.i,self.p.road.end,side,1.25))
                    self.assertLess(option.curve.length+option.curve.delay,option.room)
                    last=self.drive(dt)
                    self.assertTrue(self.trip.completed)
                    self.assertGreater(self.bodies[0].p.real,last.x)
