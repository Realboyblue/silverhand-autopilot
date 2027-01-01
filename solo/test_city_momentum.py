from dataclasses import replace
from unittest import TestCase
from engine import Trip
from pilot import street_budget
from style import Profile
from test_connector_slide import setup
from performance import catch_power

class CityMomentum(TestCase):
    def test_low_impulse_scrapes_do_not_spend_a_trip_allowance(self):
        p,s=setup(1,True)
        for mode in (22,29,37):
            trip=Trip(None,Profile(mode,False,True,True),None,None,None,None)
            for n in range(1,14):
                a=replace(s,seq=s.seq+n,t=s.t+.04*n,hp=s.hp-.65*n)
                self.assertEqual(trip.mobile_after_damage(a,s),mode>22)
            self.assertAlmostEqual(trip.damage,8.45)
            self.assertFalse(trip.mobile_after_damage(replace(a,t=a.t+.04,seq=a.seq+1,vx=2,hp=a.hp-.2),s))

    def test_street_only(self):
        p,s=setup(1,True)
        world=p.c.world
        def limit(frame):return street_budget(p.profile,frame,0,0,0,world)
        self.assertIsNone(limit(s))
        s=replace(s,assist=6)
        self.assertEqual(limit(s),7.75)
        for changes in (dict(air=1),dict(mass=1500),dict(t=1.2)):
            self.assertIsNone(limit(replace(s,**changes)))
        world.tracks[9]=object()
        self.assertIsNone(limit(s))

    def test_turn_in_and_traffic_veto(self):
        for d in (1,-1):
            for assist in (0,5,6):
                p,s=setup(d,True)
                s=replace(s,vx=10,assist=assist)
                p.road.k[40:65]=[d*.060]*25
                def command(a):return p.slide.command(p,a,.01,.01,0.,d*.06,77.,(.6,0,0))
                self.assertEqual(command(s)[0][2],int(assist==6))
                p.c.world.tracks[1]=object()
                self.assertEqual(command(replace(s,t=1.03,seq=6)),((.6,0,0),False))
        self.assertEqual(catch_power(1,.4,.25,.9,.13),.55)
        self.assertEqual(catch_power(1,.4,-.1,.9,.13),0.)
