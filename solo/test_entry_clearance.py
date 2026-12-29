"""Stationary civilian clearance on a surveyed forward rejoin."""
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase

from departure import Departure, arc, clear_flank
from drive import state
from traffic import Actor


class EntryClearance(TestCase):
    def setUp(self):
        self.s=state('10 2 car 3 .03 0 0 .38 0 0 0 1 0 0 100 0 0 1 1 0 380 4 0 0 10'.split())
        self.a=Actor(4.9+2.41j,0,-1,.38,False,3.,0,still_s=3.)
        self.scan=[10]+[100]*24

    def entry(self,k=-.1,sign=1,bike=False,fine=True,n=10):
        tile=SimpleNamespace(room=lambda p:5.,height=lambda p:0.,fine=fine)
        poses=[arc(0,1,sign*i*.5,k) for i in range(1,n+1)]
        d=Departure(tile,self.s,[(sign,k,poses)],bike)
        d.world=SimpleNamespace(refresh=lambda *args:None,tracks={},observed=set())
        return d

    def tick(self,d,t,a=None,age=0.,speed=0.,lost=False,extra=False):
        s=replace(self.s,t=t,vx=speed)
        w=d.world
        w.stamp,w.seq=t-age,self.scan[0]
        w.tracks={} if lost else {'car':replace(a or self.a,stamp=w.stamp)}
        if extra:
            w.tracks['other']=replace(self.a,pos=-5.,stamp=w.stamp)
        w.observed=set(w.tracks)
        return d.step(s,self.scan)

    def start(self,d):
        for t in (3.,3.3,3.6):
            self.assertEqual(self.tick(d,t)[-1],'entrybrake')
        cmd=self.tick(d,3.7,age=.1)
        self.assertGreater(cmd[1],0)
        self.assertLessEqual(cmd[1],.24)

    def test_creep_requires_repeated_clear_sweeps_and_keeps_deadline(self):
        d=self.entry()
        self.start(d)
        for t in (4.,4.2,4.4):
            self.assertGreater(self.tick(d,t,speed=.6)[1],0)
        self.assertEqual(self.tick(d,4.6,speed=1.2)[-1],'entrybrake')
        with self.assertRaisesRegex(ValueError,'departure tracking'):
            self.tick(d,29.1)

    def test_forward_arc_tracks_to_stop_then_hands_back(self):
        d=self.entry()
        self.start(d)
        for i in range(1,51):
            q,f=arc(0,1,.1*i,-.1)
            self.s=replace(self.s,x=q.real,y=q.imag,fx=f.real,fy=f.imag)
            cmd=self.tick(d,3.7+.14*i,speed=.7)
            if i<=45:
                self.assertGreater(cmd[1],0)
        self.assertEqual(cmd[-1],'entrybrake')
        self.tick(d,11.)
        self.tick(d,11.6)
        self.assertIsNone(self.tick(d,11.7))

    def test_only_final_forward_car_rejoin(self):
        # A longer arc swings the flank back into the actor at its end.
        for options in (dict(sign=-1),dict(k=.1),dict(n=12),dict(bike=True),dict(fine=False)):
            d=self.entry(**options)
            for t in (3.,3.6,3.7):
                self.assertEqual(self.tick(d,t)[-1],'entrybrake')

    def test_occupied_sweep_and_uncertainty_revoke_immediately(self):
        for change in (dict(pedestrian=True),dict(police=True),dict(pursuing=True),
                       dict(velocity=.01),dict(heading=0),dict(turn_rate=.01),
                       dict(still_s=2.),dict(error=.1),dict(pos=4.9+2.3j),
                       dict(heading=1j),dict(pos=4.9-2.8j)):
            with self.subTest(change=change):
                d=self.entry()
                self.start(d)
                self.assertEqual(self.tick(d,3.8,replace(self.a,**change))[-1],'entrybrake')

    def test_stale_lost_and_other_actor_stay_blocked(self):
        for options in (dict(age=.18),dict(lost=True),dict(extra=True)):
            d=self.entry()
            self.start(d)
            for t in (3.8,4.6,5.4):
                self.assertEqual(self.tick(d,t,**options)[-1],'entrybrake')

    def test_forward_ray_still_vetoes(self):
        d=self.entry()
        self.start(d)
        self.scan[1]=5.54
        self.assertEqual(self.tick(d,3.8)[-1],'entrybrake')

    def test_rear_disc_plane_must_hold_for_entire_sweep(self):
        for f in (1,1j,-1,-1j):
            a=replace(self.a,pos=-6.3*f,heading=f)
            poses=[(.5*f,f,0),(f,f,0)]
            self.assertTrue(clear_flank(a,0,f,poses,.11))
            self.assertFalse(clear_flank(replace(a,pos=-6.*f),0,f,poses,.11))
            self.assertFalse(clear_flank(replace(a,pos=6.3*f),0,f,poses,.11))
            poses.extend([(.35*f,f,0),(-.5*f,f,0)])
            self.assertFalse(clear_flank(a,0,f,poses,.11))

    def test_conservative_between_samples_and_under_rotation(self):
        for f in (1,1j,-1,-1j):
            a=replace(self.a,pos=f*(3+2.352j),heading=-f)
            self.assertTrue(clear_flank(a,0,f,[(.5*f,f,0)],.04))
            self.assertFalse(clear_flank(a,0,f,[(1.2*f,f,0)],.04))
            self.assertFalse(clear_flank(a,0,f,[(*arc(0,f,.5,.16),.16)],.04))
