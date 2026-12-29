import math
import unittest
from dataclasses import replace

from network import Network
from scenarios import TrafficCar,TrafficRoute,downstream,fold,start
from sensors import overlap


def lane(k,points,exits=(),incoming=()):
    return dict(id=k,width=5,flags=17,group=1,points=points,
                exits=exits,incoming=incoming)


def route(points):
    road=Network([lane(1,points)]).lanes[1]
    return TrafficRoute([(road,0,road.length)])


def vehicle(path,key,s,speed):
    p,z,f=path.at(s)
    return TrafficCar(key,p,f,z+.42,speed,path=path,station=s,cruise=speed)


class GraphTraffic(unittest.TestCase):
    def setUp(self):
        self.path=route([(0,0,0),(200,0,0)])
        self.car=vehicle(self.path,1,6,12)
        self.ego=start(45+0j,0,1,155+0j,0)

    def test_directed_continuation_and_gap(self):
        net=Network([
            lane(1,[(1,1,0),(81,1,0)],[(2,0,0,80,0),(4,0,0,80,0)]),
            lane(2,[(81.3,1,0),(150,1,0)],[(3,0,0,68.7,0)],[1]),
            lane(3,[(150,1,0),(200,1,0)],incoming=[2]),
            lane(4,[(81,1,6),(150,1,6)],incoming=[1])])
        net.shifts[2,68.7,3,0]=[]
        path=TrafficRoute(downstream(net,[(net.lanes[1],0,30)],fold(1+1j)))
        self.assertAlmostEqual(path.length,149)
        self.assertAlmostEqual(path.at(80.1)[0],81.1+1j)
        self.assertAlmostEqual(path.at(300)[0],150+1j)
        b=vehicle(path,1,10,10)
        for i in range(500):
            b.advance(i*.04,.04)
        self.assertAlmostEqual(b.speed,0)
        self.assertAlmostEqual(b.p.real,150-b.half,delta=.2)

    def test_no_traffic_extension_across_geographic_split(self):
        net=Network([
            lane(1,[(1100,1,0),(1240,1,0)],[(2,0,0,140,0)]),
            lane(2,[(1240,1,0),(1350,1,0)],incoming=[1])])
        self.assertNotEqual(fold(1100+1j),fold(1350+1j))
        path=TrafficRoute(downstream(net,[(net.lanes[1],0,90)],fold(1100+1j)))
        self.assertEqual(path.length,140)

    def test_curvature_braking_and_resume(self):
        arc=[(40+9*math.sin(i*.1),9-9*math.cos(i*.1),0) for i in range(1,16)]
        path=route([(0,0,0),(40,0,0),*arc,(49,9,0),(49,100,0)])
        b=vehicle(path,1,5,11)
        speeds=[]
        for i in range(315):
            prev=b.speed
            b.advance(i*.04,.04)
            self.assertGreaterEqual(b.speed-prev,-.241)
            self.assertLessEqual(b.speed-prev,.081)
            if 41<=b.station<=50:
                speeds.append(b.speed)
        self.assertLess(max(speeds),6)
        self.assertAlmostEqual(b.speed,11)

    def test_stopped_car_and_moving_release(self):
        b=replace(self.car)
        for i in range(350):
            b.follow(self.ego,2.5,1.04,[b])
            b.advance(i*.04,.04)
        self.assertEqual(b.speed,0)
        self.assertAlmostEqual(45-b.p.real-b.half-2.5,2,delta=.2)
        b.follow(replace(self.ego,y=5),2.5,1.04,[b])
        b.advance(14,.04)
        self.assertGreater(b.speed,.07)
        self.assertEqual(self.car.station,6)

    def test_late_cut_in_still_hits(self):
        b=self.car
        ego=replace(self.ego,x=12.)
        for i in range(3):
            b.follow(ego,2.5,1.04,[b])
            b.advance(i*.04,.04)
        self.assertGreater(b.speed,11)
        self.assertTrue(overlap(12,1,2.5,1.04,b))

    def test_do_not_follow_adjacent_or_other_deck(self):
        for ego in [replace(self.ego,y=4),replace(self.ego,z=7)]:
            self.car.follow(ego,2.5,1.04,[self.car])
            self.assertTrue(math.isinf(self.car.following))

    def test_npc_queue(self):
        a=self.car
        b=vehicle(self.path,2,35,4)
        ego=replace(self.ego,y=10)
        for i in range(400):
            for car in (a,b):
                car.follow(ego,2.5,1.04,[a,b])
                car.advance(i*.04,.04)
            self.assertFalse(overlap(a.p,a.f,a.half,a.wide,b))
        self.assertAlmostEqual(a.speed,b.speed,delta=.05)
        self.assertAlmostEqual(b.station-a.station-a.half-b.half,2+b.speed,delta=.2)
