"""Pursuit decisions require an observed car and a real choice of exits."""
import unittest
from types import SimpleNamespace as Data
from dataclasses import replace
from traffic import Actor
from engine import blocked_exit
from pursuit import interceptors
from test_solo import sample


class Interception(unittest.TestCase):
    def test_early_hold_before_police_roadblock(self):
        s=sample()
        for axis in (1,1j,-1,-1j):
            r=Data(p=[axis*i for i in range(100)],f=[axis]*100,deck=[0]*100,end=99,
                   ids=[1]*32+[2]*15+[3]*53,junction=list(range(32,0,-1))+[0]*15+[99]*53)
            node=Data(flags=49)
            net=Data(lanes={2:node,4:node},next={1:[(32,2,0),(32,4,0)]},matches=lambda *args:[])
            car=Actor(axis*60,0j,axis*1j,.42,True,s.t,.2,pursuing=True)
            w=Data(stamp=s.t,tracks={5:car},observed={5})
            pilot=Data(road=r,i=0,c=Data(world=w),retreat=None,planner=Data(waiting={}))
            def detect():
                return blocked_exit(net,pilot,s,interceptors(w,s))
            self.assertEqual(detect(),(32,3))
            self.assertIsNone(blocked_exit(net,pilot,s))
            for change in [dict(pursuing=False),dict(velocity=axis*3),dict(height=4),
                           dict(pos=axis*(60+3j)),dict(stamp=s.t-.1),dict(pedestrian=True)]:
                w.tracks[5]=replace(car,**change)
                self.assertIsNone(detect(),change)
            w.tracks[5]=car
            w.observed.clear()
            self.assertIsNone(detect())
            w.observed.add(5)
            net.next[1].pop()
            self.assertIsNone(detect())

    def test_detour_reaches_original_pin_on_both_sides(self):
        from math import cos,pi
        from test_route_retry import street
        from scenarios import start,Body,Network,Case,Scene
        from routes import link_merges
        from rollout import run

        for side in (-1,1):
            def bend(back):
                points=[]
                for x in range(0,61,3):
                    u=(60-x if back else x)/60
                    points.append(x+(190 if back else 0)+side*10j*(1-cos(pi*u)))
                return points

            # Two real exits, one stationary crosswise interceptor.
            # The bypass rejoins the original road before the pin.
            lanes=[street(1,[-115,0],outgoing=[2,3]),
                   street(2,[0,18],incoming=[1],outgoing=[4],flags=49),
                   street(3,bend(False),incoming=[1],outgoing=[5],flags=49),
                   street(4,[18,250],incoming=[2],outgoing=[7]),
                   street(5,[60+20j*side,190+20j*side],incoming=[3],outgoing=[6]),
                   street(6,bend(True),incoming=[5],outgoing=[7],flags=49),
                   street(7,[250,420],incoming=[4,6])]
            net=Network(lanes)
            link_merges(net)
            scene=Scene(net)
            for seed,x in enumerate((40,48,54)):
                with self.subTest(side=side,block=x):
                    s=start(-54+0j,7,1,355+0j,7)
                    case=Case(seed,'closure',s,[Body(1,x+0j,1j,7.42,kind=1)],
                              scene,fault='pursuit')
                    trace=[]
                    result=run(case,'full',trace=trace)
                    self.assertEqual(result['changes'],1)
                    self.assertTrue(result['arrived'])
                    self.assertEqual(result['contact_count'],0)
                    self.assertGreater(max(row[2]*side for row in trace),18)
                    self.assertLess(abs(complex(*trace[-1][1:3])-355),4)
