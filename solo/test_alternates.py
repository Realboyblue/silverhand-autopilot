from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from network import Network
from routes import link_merges
from alternates import tight_routes
import cmath,math
from types import SimpleNamespace


def elbow(turn=2.,width=10):
    """Three synthetic roads with a four metre radius turn."""
    axis=cmath.exp(1j*turn)
    radius=4
    d=radius*math.tan(turn/2)
    arc=[-d+radius*1j*(1-cmath.exp(1j*turn*i/10)) for i in range(11)]
    length=40-2*d+sum(abs(q-p) for p,q in zip(arc,arc[1:]))
    rows=[]
    for i,points in enumerate(([-120,-20],[-20,*arc,20*axis],[20*axis,120*axis])):
        rows.append(dict(id=i,group=1,flags=49 if i==1 else 17,width=width,
            incoming=[i-1] if i else [],exits=[[i+1,255,0,100 if i==0 else length,0]] if i<2 else [],
            points=[(p.real,p.imag,7) for p in points]))
    n=Network(rows)
    link_merges(n)
    s=SimpleNamespace(x=-95,y=0,z=7.42,fx=1,fy=0,gx=95*axis.real,gy=95*axis.imag,gz=7)
    return n,s


class Alternates(unittest.TestCase):
    def test_kerb_runout_requires_lane_width_alignment_and_room(self):
        from routes import kerb_stop
        net=Network([dict(id=0,group=1,width=5,flags=17,incoming=[],exits=[],
                          points=[(0,0,0),(100,0,0)])])
        parts=[(0,0,60)]
        for sign in (1,-1):
            self.assertEqual(kerb_stop(net,parts,60+sign*4.7j),([(0,0,61.85)],1.25))
        self.assertEqual(parts,[(0,0,60)])
        for pin in (60+5.2j,61+4j):
            self.assertIsNone(kerb_stop(net,parts,pin))
        self.assertIsNone(kerb_stop(net,[(0,0,96)],96+4j))
        net.lanes[0].width=4
        self.assertIsNone(kerb_stop(net,parts,60+4j))
        net.lanes[0].width=5
        net.lanes[0].flags=49
        self.assertIsNone(kerb_stop(net,parts,60+4j))

    def test_parallel_stop_after_a_gentle_bend_checks_both_lanes(self):
        from routes import adjacent_stop
        from network import Match
        def choice(lip=0,turn=.45):
            net=Network([dict(id=i,group=7,width=5,flags=17,incoming=[],exits=[],
                points=[(0,5*i+5,0),(50,5*i+turn,lip*i),(60,5*i,0),
                        (90,5*i,0)][::1-2*i]) for i in (0,1)])
            return adjacent_stop(net,[(0,0,net.lanes[0].s[2])],60+5j,
                                 [Match(1,30,0,0,0)],{1})
        self.assertIsNotNone(choice())
        self.assertIsNone(choice(lip=.3))
        self.assertIsNone(choice(turn=1.))

    def test_opposite_pin_on_shared_polygon_edge_keeps_directed_stop(self):
        from routes import alternatives
        from test_route_retry import pose
        for side in (-1,1):
            def row(i,lo):
                x,y=5*i*side,side*lo
                return dict(id=i,group=88,width=5,flags=17,incoming=[],exits=[],
                    polygon=[[0,y],[120,y],[120,x+side*2.5],[0,x+side*2.5]],
                    points=[(0,x,7),(120,x,7)][::1-2*i])
            pin=112.01+5j*side
            start=pose(10+0j,1,pin)
            for low in (2.5,2.75):
                n=Network([row(0,-2.5),row(1,low)])
                options=list(alternatives(n,start,29))
                if low>2.5:
                    self.assertFalse(options)
                    continue
                road,plan=options[0]
                self.assertEqual(road.goal,pin)
                self.assertEqual(road.stop_bound,1.25)
                self.assertEqual(set(road.ids),{0})
                self.assertFalse(any(n.next.values()))
                self.assertFalse(list(alternatives(n,start,29,avoid={1})))

    def test_parallel_requires_reachable_contiguous_level_pair(self):
        from routes import adjacent_stop
        from network import Match
        net=Network([dict(id=i,group=7,width=5,flags=17,incoming=[],exits=[],
                      points=[(a,5*i,0),(b,5*i,0)]) for i,(a,b) in enumerate(((0,90),(90,0)))])
        def choice(connected=True):
            return adjacent_stop(net,[(0,0,60)],60+5j,[Match(1,30,0,0,0)],{1} if connected else set())
        self.assertEqual(choice(),([(0,0,62.45)],1.25))
        self.assertIsNone(choice(False))
        for lane,key,value in [(0,'width',4),(1,'group',8),(1,'z',[.25,.25]),
                               (0,'flags',32),(1,'flags',32)]:
            item=net.lanes[lane]
            prior=getattr(item,key)
            setattr(item,key,value)
            self.assertIsNone(choice(),key)
            setattr(item,key,prior)

    def test_original_pose_directed_geometry_and_pin(self):
        from routes import alternatives
        n,s=elbow()
        self.assertIn(1,n.tight)
        self.assertIsNone(next(alternatives(n,s,22),None))
        original={i:list(v) for i,v in n.next.items() if v}
        road,plan=next(tight_routes(n,s,22))
        self.assertEqual(plan['pin'],[s.gx,s.gy,s.gz])
        self.assertEqual(road.goal,complex(s.gx,s.gy))
        self.assertLess(abs(road.p[0]-complex(s.x,s.y)),.05)
        self.assertLess(abs(road.p[-1]-road.goal),1.1)
        self.assertLessEqual(max(map(abs,road.k)),.129)
        self.assertTrue(all(abs(h-7)<.01 for h in road.deck))
        self.assertEqual([i for i,_,_ in plan['parts']],[0,1,2])
        self.assertEqual({i:v for i,v in n.next.items() if v},original)

    def test_do_not_ignore_direction_budget_avoidance_or_height(self):
        n,s=elbow()
        self.assertIsNone(next(tight_routes(n,s,22,avoid=(1,)),None))
        self.assertIsNone(next(tight_routes(n,s,22,budget=30),None))
        s.fx=-1
        self.assertIsNone(next(tight_routes(n,s,22),None))
        s.fx=1
        s.gz+=3
        self.assertIsNone(next(tight_routes(n,s,22),None))

    def test_acute_elbow_keeps_original_gate(self):
        n,s=elbow(turn=2.1,width=8.)
        road,plan=next(tight_routes(n,s,22))
        self.assertEqual(plan['pin'],[s.gx,s.gy,s.gz])
        self.assertEqual([i for i,_,_ in plan['parts']],[0,1,2])
        self.assertLess(abs(road.p[-1]-complex(s.gx,s.gy)),1.1)
        self.assertLessEqual(max(map(abs,road.k)),.129)
        self.assertIsNone(next(tight_routes(n,s,22,avoid=(1,)),None))
        n,s=elbow(turn=2.1,width=5.)
        self.assertIsNone(next(tight_routes(n,s,22),None))

    def test_insufficient_clearance_or_missing_link(self):
        narrow,s=elbow(width=2.)
        self.assertIsNone(next(tight_routes(narrow,s,22),None))
        n,s=elbow()
        n.next[1]=[]
        self.assertIsNone(next(tight_routes(n,s,22),None))
