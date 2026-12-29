import unittest
from network import Network, Match, reference


def lane(i, x, y, end, links=(), prev=(), z=0, group=1):
    return dict(id=i, width=5, flags=17, group=group, points=[[x,y,z],[end,y,z]],
                exits=[[k,255,0,a,b] for k,a,b in links],incoming=prev)


def at(i, station):
    return Match(i,station,0,0,0)


class NetworkTest(unittest.TestCase):
    def test_access_is_not_a_through_road(self):
        side=dict(lane(2,100,0,200,[(3,100,0)],[1]),flags=145)
        n=Network([lane(1,0,0,100,[(2,100,0)]),side,
                   lane(3,200,0,300,prev=[2]),lane(4,100,5,200)])
        n.add_changes()
        self.assertFalse(n.shifts)
        self.assertEqual([d for _,_,d,_ in n.search(at(1,50),[at(2,60),at(3,30)])],[110])
        self.assertFalse(list(n.search(at(1,50),[at(3,30)])))
        self.assertTrue(list(n.search(at(2,60),[at(3,30)])))

    def test_nonterminal(self):
        n=Network([lane(1,0,0,100,[(2,80,80)]),
                   lane(2,0,0,100,[(3,20,0),(4,90,0)],[1]),
                   lane(3,20,0,110,prev=[2]),lane(4,90,0,120,prev=[2])])
        choices=list(n.search(at(1,50), [at(3,60),at(4,10)]))
        self.assertEqual(choices,[(0,0,50,[(1,50,80),(2,80,90),(4,0,10)])])
        self.assertFalse(list(n.search(at(1,50), [at(4,10)], {2})))

    def test_grade_and_direction(self):
        n=Network([lane(1,0,0,100,[(2,100,0),(3,100,0),(4,100,0)]),
                   lane(2,100,0,150,prev=[1],z=7),lane(3,100,0,0,prev=[1]),
                   lane(4,100,4,150,prev=[1])])
        self.assertEqual(n.audit, dict(deck=1,heading=1,gap=1))
        self.assertEqual([m.lane for m in n.matches(100,0,3,1,1)], [1])
        self.assertFalse(n.next[1])

    def test_parallel_requires_explicit_hypothesis(self):
        n=Network([lane(1,0,0,120),lane(2,0,5,120),lane(3,0,10,120,z=6),
                   lane(4,120,-5,0),lane(5,0,-5,120,group=2)])
        self.assertFalse(list(n.search(at(1,10),[at(2,115)])))
        n.add_changes()
        self.assertEqual({k for _,k,_ in n.next[1]}, {2})
        *_,parts=next(n.search(at(1,10),[at(2,115)]))
        road=reference(list(n.geometry(parts)),115+7j,24)
        self.assertEqual(road.goal,115+7j)
        self.assertLess(abs(road.p[-1]-(115+5j)),1)
        self.assertEqual(len(road.deck),road.end+1)

    def test_split_before_a_different_exit(self):
        from lattice import Curve, Planner
        from corridor import Corridor
        from types import SimpleNamespace
        rows=[lane(1,0,0,100,[(3,100,0)]),lane(2,0,5,100,[(4,100,0)]),
              lane(3,100,0,130,[(5,30,0)],[1]),lane(4,100,5,130,[(6,30,0)],[2]),
              lane(5,130,0,200,prev=[3],group=2),lane(6,130,5,200,prev=[4],group=3)]
        rows[2]['flags']=rows[3]['flags']=49
        n=Network(rows)
        parts=[(1,0,100),(3,0,30),(5,0,70)]
        splits=list(n.splits(parts))
        self.assertEqual(splits,[(3,1)])
        r=reference(list(n.geometry(parts)),200,25,[3],splits)
        p=Planner(Corridor(r,r.end),25)
        s=SimpleNamespace(planar=15)
        left=Curve(85,0,0,3.65,26,4)
        self.assertEqual(p.split_room(s,85,left),0)
        self.assertGreater(p.split_room(s,0,left),55)
        self.assertEqual(p.split_room(s,85,Curve(85,0,0,-3.65,26,4)),float('inf'))
        rows[-1]['group']=2
        self.assertFalse(list(Network(rows).splits(parts)))


class MergeTest(unittest.TestCase):
    def test_swept_return_behind_observed_target(self):
        from types import SimpleNamespace
        from corridor import Corridor, Row
        from path import Path
        from lattice import Planner
        from traffic import Actor
        c=Corridor(Path([0,150],24),150)
        planner=Planner(c,24)
        w=c.world
        w.stamp=1.
        w.observed={'lead'}
        s=SimpleNamespace(x=35,y=3.65,z=.42,planar=6,fx=1,fy=0,t=1.)
        for j in range(37,120,3):
            c.rows[j]=Row(j,1,[(0,0)]*9)
        for x,v,blocked,ok in [(45,8,False,False),(65,1,False,False),
                               (65,8,True,False),(65,8,False,True)]:
            a=Actor(x,v,1,0,False,1,.1)
            w.tracks={'lead':a}
            planner.waiting={'lead':10}
            planner.reservations={'lead':a}
            c.transient=[(45+2j,1)] if blocked else []
            planner.plan(s,35,s.y,0,0)
            self.assertEqual(not planner.waiting,ok)
            self.assertFalse(planner.passed)


class TerminalTest(unittest.TestCase):
    def test_parallel_requires_supported_same_surface_clear_and_parked(self):
        from terminal import evidence,STATIONS
        from corridor import Row
        from types import SimpleNamespace as NS
        road=NS(p=[0j],f=[1],goal=-2+5j,deck=[0]*8,stop_bound=1.25)
        rows={j:Row(j,1,[(0,0)]*18) for j in STATIONS}
        c=NS(road=road,terminal=rows,world=NS(stamp=1.1,tracks={}),hits={},transient=[])
        s=NS(t=1.2,x=-2,y=1.15,z=.42,gz=0,fx=1,fy=0,planar=0)
        def valid(waiting=False):
            return evidence(c,s,s,waiting)['same_deck']
        self.assertTrue(valid())
        self.assertFalse(valid(True))
        for field,bad in [('y',1.6),('fy',.12),('z',3),('planar',.3),('t',2)]:
            old=getattr(s,field)
            setattr(s,field,bad)
            self.assertFalse(valid(),field)
            setattr(s,field,old)
        c.hits[1]=(-2+4j,1.1,0.)
        self.assertFalse(valid())
        c.hits.clear()
        for cell in ((.17,0),(-997,0)):
            rows[-2].ground[13]=cell
            self.assertFalse(valid())

    def test_stopping_approach(self):
        from terminal import approach_offset,measured_support,STATIONS
        from corridor import Row
        from types import SimpleNamespace as NS
        road=NS(p=[0],f=[1],goal=6j,deck=[0]*8)
        rows={j:Row(j,1,[(0,0)]*13+[(-997,0)]*5) for j in STATIONS}
        c=NS(road=road,terminal=rows)
        self.assertAlmostEqual(approach_offset(c,1.2),1.95)
        self.assertIsNone(approach_offset(c,2))
        s=NS(t=1.2,z=.42)
        road.deck=[.8]*8
        self.assertIsNone(approach_offset(c,1.2))
        self.assertEqual(len(measured_support(c,s,-2+0j,0)),17)
        road.deck=[2.]*8
        self.assertFalse(measured_support(c,s,-2+0j,0))
        road.deck=[0]*8
        rows[-2].ground[8]=(-998,0)
        self.assertFalse(measured_support(c,s,-2+0j,0))
        self.assertIsNone(approach_offset(c,1.2))

    def test_footprint(self):
        from terminal import nearest,window,STATIONS
        spans={j:(-4,3) for j in STATIONS}
        self.assertEqual(nearest(spans,6.25j).miss,4.5)
        spans[2]=(-4,1.6)
        self.assertAlmostEqual(window(spans,0)[1],.35)
        self.assertLess(window(spans,0,.12)[1],.1)
        del spans[-3]
        self.assertIsNone(window(spans,0))

    def test_terminal_capture(self):
        from corridor import Row
        from terminal import support,STATIONS
        rows={j:Row(j,1,[(0,0)]*18) for j in STATIONS}
        self.assertEqual(len(support(rows,1.5,0)),17)
        self.assertFalse(support(rows,2,0))
        self.assertFalse(support(rows,1.4,7))

    def test_grade_sampling(self):
        from terminal import strips,support,STATIONS
        from corridor import Row
        from types import SimpleNamespace as NS
        road=NS(p=[0],f=[1])
        tags=[tag for tag,*_ in strips(road,14,7) if tag>0]
        self.assertEqual(tags,[22014,22015,22016])
        rows={j:Row(j,1,[(j*.16,0)]*18) for j in STATIONS}
        self.assertEqual(len(support(rows,1.5,0,.16)),17)
