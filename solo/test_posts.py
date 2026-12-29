"""Synthetic post and bumper clearance tests."""
from dataclasses import replace
from math import sqrt
from types import SimpleNamespace
import unittest

from rollout import run
from sensors import Body, PostField, Sensor
from scenarios import fixture, start
from surface import Surface


def tile(*rows,origin=0j):
    header=f'1 1 {origin.real} {origin.imag} .42 {len(rows)} 1 .8'
    return Surface([header,*rows,header])


def scene(*surveys):
    return SimpleNamespace(surveys=surveys,ground=lambda p,z:0.)


class SurveyTests(unittest.TestCase):
    def setUp(self):
        self.first=start(0j,0,1+0j,120,0,True)

    def test_only_positive_returns(self):
        rough=tile('-999','0 0 0','1 0 0',origin=4)
        self.assertTrue(rough.steps)
        observer=Sensor(scene(rough),[])
        self.assertEqual(observer.observe(self.first)[1:],[100.]*32)
        self.assertFalse(observer.posts.contact(self.first,replace(self.first,x=8),1,.5))

    def test_measured_posts_are_never_actors_or_generated_survey_holes(self):
        observer=Sensor(scene(tile('0 0 0 5 0',origin=5)),[])
        scan=observer.observe(self.first)
        self.assertAlmostEqual(scan[6],5-PostField.radius)
        self.assertEqual(scan[4:6],[100.,100.])
        self.assertEqual(observer.world.split()[23:],['gap','1','1'])
        self.assertEqual(observer.static,[])
        synthetic=observer.survey(self.first)
        self.assertEqual(synthetic.blocked,set())
        self.assertEqual(synthetic.posts,[])

    def test_gap_and_height(self):
        observer=Sensor(scene(tile('0 0 0 5 -.8','0 0 0 5 .8','4 0 0 5 0')),[])
        self.assertEqual(observer.observe(self.first)[1:10],[100.]*9)
        self.assertFalse(observer.posts.contact(self.first,replace(self.first,x=10),1,.46))
        other=replace(self.first,z=4.42,seq=5)
        self.assertLess(observer.observe(other)[6],5)
        self.assertTrue(observer.posts.contact(other,replace(other,x=10),1,.46))

    def test_intermediate_axial_ranges_preserve_rear_and_outer_rays(self):
        observer=Sensor(scene(tile('0 0 0 32 .5',origin=32)),[])
        scan=observer.observe(self.first)
        self.assertEqual(scan[1:22],[100.]*21)
        self.assertEqual(scan[-3:],[100.]*3)
        self.assertEqual([i for i,d in enumerate(scan[22:-3]) if d<32],[5,6])

    def test_swept_crossing_and_reverse(self):
        observer=Sensor(scene(tile('0 0 0 -6 0',origin=-6)),[])
        self.assertTrue(observer.posts.contact(self.first,replace(self.first,x=-13),1,.46))
        self.assertAlmostEqual(observer.observe(self.first)[-2],6-PostField.radius)
        self.assertEqual(observer.scan[1:10],[100.]*9)

    def test_angled_beam_and_nearest(self):
        # A measured return halfway along the outermost left ray.
        point=complex(30.425,3.5)
        observer=Sensor(scene(tile(f'0 0 0 {point.real} {point.imag}')),[])
        expected=point.real-PostField.radius/sqrt(1+(5/55.15)**2)
        self.assertAlmostEqual(observer.observe(self.first)[21],expected)
        wall=Body(1,4+0j,1,.42,kind=3,half=.1,wide=.1)
        observer=Sensor(scene(tile('0 0 0 5 0')),[wall])
        self.assertAlmostEqual(observer.observe(self.first)[6],3.9)

    def test_body_scoring(self):
        case=fixture(1,'clear')
        case.scene.surveys=(tile('0 0 0 2 0',origin=2),)
        result=run(case,limit=.2)
        self.assertTrue(result['collision'],result)
        self.assertEqual(result['reason'],'survey post contact')
        self.assertFalse(result['arrived'])
