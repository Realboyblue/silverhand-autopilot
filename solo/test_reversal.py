"""The width estimate can veto a detour. Only a live survey grants access."""
from types import SimpleNamespace
from unittest import TestCase
from engine import Network
from reversal import room


def strip(i,y,z=0,group=7,end=20):
    return dict(id=i,width=5,flags=17,group=group,exits=[],incoming=[],
                points=[(-20,y,z),(end,y,z)][::(-1 if i==2 else 1)],
                polygon=[(-20,y-2.5),(end,y-2.5),(end,y+2.5),(-20,y+2.5)])


class ReversalWidth(TestCase):
    def setUp(self):
        self.road=SimpleNamespace(p=[0j],f=[1+0j],deck=[0],ids=[1],reverse_lane=2)

    def test_car_needs_room_beyond_two_lanes(self):
        two=[strip(1,0),strip(2,5)]
        self.assertFalse(room(Network(two),self.road,False))
        self.assertTrue(room(Network(two),self.road,True))
        self.assertTrue(room(Network(two+[strip(3,10)]),self.road,False))

    def test_disconnected_or_short_strip_is_never_extra_width(self):
        for extra in (strip(3,11),strip(3,10,z=2),strip(3,10,group=9),strip(3,10,end=4)):
            roads=Network([strip(1,0),strip(2,5),extra])
            self.assertFalse(room(roads,self.road,False))
        self.assertFalse(room(Network([strip(1,0),strip(2,5.5)]),self.road,True))

    def test_bike_can_survey_near_a_group_boundary(self):
        n=Network([strip(1,0,end=2),strip(2,5,end=2)])
        self.assertTrue(room(n,self.road,True))
        self.assertFalse(room(n,self.road,False))
