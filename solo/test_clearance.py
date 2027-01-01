"""Stationary rear-quarter clearance and road-aligned long rays."""
from cmath import exp
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase

from network import reference
from physics import Vehicle
from pilot import Pilot
from scenarios import start
from sensors import Sensor,Body,overlap
from style import Profile
import test_horizon


class Clearance(TestCase):
    def gap(self,side,dt,kind=0):
        road=reference([(0j,0,1),(220+0j,0,1)],220,37)
        road.opposing={}
        f=exp(.078j*side)
        pt=40+1.3j*side
        first=start(pt,0,f,220,0)
        bodies=[Body(1,pt+f*complex(-2.1,-2.5*side),f*exp(.07j*side),.42,kind=kind),
                Body(2,pt+f*complex(5.4,3.45*side),-f*exp(-.03j*side),.42)]
        sensor=Sensor(SimpleNamespace(ground=lambda *_:0.,strip=lambda *_:[(0.,0.)]*9),bodies)
        sensor.passing_survey=sensor.full_send_car=True
        p=Profile.parse('37','0','hoon','1').apply(Pilot(road,road.end,37,None))
        p.i=p.station=40
        p.c.sensor=sensor
        car=Vehicle(first)
        s=first
        phases=set()
        while s.t<9 and s.x<59:
            cmd=p(s,first,sensor.observe(s))
            phases.add(cmd[-1].split(',')[0])
            s=car.step(cmd[:4],dt)
            for a in bodies:
                self.assertFalse(overlap(complex(s.x,s.y),complex(s.fx,s.fy),2.5,1.04,a))
        return s.x-40,phases

    def test_escape_without_contact(self):
        for side in (1,-1):
            for dt in (.033,.045,.054):
                distance,phases=self.gap(side,dt)
                self.assertIn('squeeze',phases)
                self.assertGreater(distance,18)

    def test_no_margin_for_protected_actors(self):
        for kind in (1,2):
            self.assertNotIn('squeeze',self.gap(1,.045,kind)[1])

    def test_angled_fan_uses_the_actual_rays(self):
        for side in (-1,1):
            for age in (0.,.5):
                slope=.02*side
                actor=Body(9,205+5.9j*side,1,.42,kind=3)
                s,p,sensor=test_horizon.Horizon().create(37,False,[actor])
                sensor.full_send_car=True
                s=replace(s,t=1.,seq=1)
                sensor.arc_line=(s.epoch,sensor.token,1-age,[(117,117,1+1j*slope,0,0,0)])
                scan=sensor.observe(s)
                p.c.world.refresh(s,sensor.world)
                p.c.rays(s,0,scan)
                if age:
                    self.assertEqual(len(scan),35)
                    self.assertEqual(p.c.aim,0)
                else:
                    self.assertEqual(len(scan),36)
                    self.assertAlmostEqual(p.c.aim,slope)
                    self.assertTrue(200<scan[31]<205)
                    self.assertTrue(p.c.in_beams(150,150*slope,1.1))
                    self.assertFalse(p.c.in_beams(150,0,1.1))
                    scan[32]=.05
                    with self.assertRaises(ValueError):
                        p.c.rays(s,0,scan)

    def test_sweeper_preserves_offset_and_measures_a_real_obstruction(self):
        for side in (-1,1):
            actor=Body(9,145+1.45j*side,1,.42,kind=3)
            s,p,sensor=test_horizon.Horizon().create(37,False,[actor])
            sensor.full_send_car=True
            s=replace(s,t=1.,seq=1)
            sensor.arc_line=(s.epoch,sensor.token,1.,[
                (5,5-2j*side,1,0,0,0),(115,115-.9j*side,1+.023j*side,0,0,0)])
            scan=sensor.observe(s)
            p.c.world.refresh(s,sensor.world)
            p.c.rays(s,0,scan)
            self.assertAlmostEqual(p.c.aim,.01*side)
            self.assertLess(scan[31],145)
            self.assertFalse(p.c.in_beams(150,-side*2.,1.1))

    def test_empty_straight_junction_can_be_measured(self):
        for speed,bike in ((37,False),(29,False),(22,False),(37,True)):
            s,p,_=test_horizon.Horizon().create(speed,bike)
            c=p.c
            c.road.junction[0]=40
            self.assertEqual(c.ahead(s,0),speed==37 and not bike)
            c.world.tracks['unknown']=object()
            self.assertFalse(c.ahead(s,0))
