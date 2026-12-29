"""Directed fork recovery and measured-departure terminal eligibility."""
from math import hypot, pi, sin
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from departure import Disconnected, UnsupportedPin, exits
from network import Network
from routes import alternatives, avoid_descent, isolated_descent, link_merges, select


def street(key,points,*,incoming=(),outgoing=(),width=5,flags=17):
    length=sum(abs(p-q) for p,q in zip(points,points[1:]))
    return dict(id=key,group=0,flags=flags,width=width,incoming=list(incoming),
                exits=[[other,255,0,length,0] for other in outgoing],
                points=[[p.real,p.imag,7] for p in points])


def pose(p,f,goal):
    return SimpleNamespace(x=p.real,y=p.imag,z=7.42,fx=f.real,fy=f.imag,planar=0.,
                           gx=goal.real,gy=goal.imag,gz=7)


def fork(axis,side):
    # Both branches enter lane 4 at station zero. The shorter one has
    # an acute double turn. Keep a shared continuation after the merge.
    def points(coords):
        return [axis*complex(p.real,side*p.imag) for p in coords]
    rows=[
        street(1,points([-80,0]),outgoing=[2,3]),
        street(2,points([0,15,9+8j,65+8j,65,80]),incoming=[1],outgoing=[4]),
        street(3,points([x-36j*sin(pi*x/80)**2 for x in range(0,81,4)]),
               incoming=[1],outgoing=[4]),
        street(4,points([80,115]),incoming=[2,3],outgoing=[5]),
        street(5,points([115,190]),incoming=[4])]
    net=Network(rows)
    link_merges(net)
    return net,pose(-55*axis,axis,150*axis)


def downhill(side=1,drop=13.5):
    """Two directed paths from a plateau to the same lower exit."""
    upper=street(1,[-260,0],outgoing=[2,3])
    for p in upper['points']:
        p[2]+=drop
    def ramp(key,points):
        record=street(key,points,incoming=[1],outgoing=[4])
        record['group']=key
        length=record['exits'][0][3]
        record['exits'][0][3]=hypot(length,drop)
        station=0.
        for j,p in enumerate(record['points']):
            if j:
                station+=abs(points[j]-points[j-1])
            p[2]+=drop*(1-station/length)
        return record
    rows=[upper,ramp(2,[0,100]),
          ramp(3,[x+side*32j*sin(pi*x/100)**2 for x in range(0,101,5)]),
          street(4,[100,360],incoming=[2,3])]
    net=Network(rows)
    link_merges(net)
    s=pose(-220,1,320)
    s.z+=drop
    return net,s


class Descent(TestCase):
    def test_one_bounded_search_for_isolated_drop_at_rest(self):
        for side in (-1,1):
            net,s=downhill(side)
            _,primary=next(alternatives(net,s,22))
            self.assertEqual(isolated_descent(net,primary['parts']),2)
            with patch.object(net,'search',wraps=net.search) as search:
                road,selected=select(net,s,22)
            self.assertEqual(search.call_count,2)
            self.assertEqual([i for i,a,b in selected['parts']],[1,3,4])
            self.assertEqual(selected['parts'][-1],primary['parts'][-1])
            self.assertEqual(road.goal,complex(s.gx,s.gy))
            self.assertLessEqual(selected['cost'],primary['cost']*1.25)
            # At the faster cruise the bend costs more than 25% in time.
            self.assertIn(2,select(net,s,37)[0].ids)

    def test_do_not_detour_from_moving_bike_occupied_or_blocked_start(self):
        net,s=downhill()
        for kwargs in (dict(bike=True),dict(avoid=(3,))):
            self.assertIn(2,select(net,s,22,**kwargs)[0].ids)
        s.planar=4.
        self.assertIn(2,select(net,s,22)[0].ids)
        self.assertIsNone(isolated_descent(net,[(2,0,100),(4,0,200)]))
        self.assertIsNone(isolated_descent(net,[(1,20,260),(2,0,55),(4,0,200)]))
        for drop in (-14,8):
            net,s=downhill(drop=drop)
            with patch.object(net,'search',wraps=net.search) as search:
                self.assertIn(2,select(net,s,29)[0].ids)
                self.assertEqual(search.call_count,1)

    def test_keep_original_when_detour_changes_stop_or_exceeds_budget(self):
        net,s=downhill()
        original=next(alternatives(net,s,22))
        other,spec=next(alternatives(net,s,22,avoid=(2,)))
        def choose(**changes):
            with patch('routes.alternatives',return_value=iter([(other,dict(spec,**changes))])):
                return avoid_descent(net,s,22,1800,original)
        self.assertIs(choose(kerb_bound=1.25),original)
        self.assertIs(choose(access=True),original)
        self.assertIs(choose(pin=[s.gx,s.gy-1,s.gz]),original)
        key,a,b=spec['parts'][-1]
        self.assertIs(choose(parts=spec['parts'][:-1]+[(key,a,b+1)]),original)
        other.limit=[5.]*len(other.limit)
        self.assertIs(choose(),original)

    def test_only_adjacent_aligned_lanes_on_the_same_deck_count(self):
        for height,reverse,expected in ((0,False,None),(5,False,1),(0,True,1)):
            main=street(1,[0,100])
            main['group']=1
            main['points'][0][2]+=16
            parallel=street(2,[5j,100+5j])
            parallel['group']=2
            parallel['points'][0][2]+=16+height
            parallel['points'][1][2]+=height
            if reverse:
                parallel['points'].reverse()
            net=Network([main,parallel])
            link_merges(net)
            parts=[(10,0,20),(1,0,100),(20,0,30)]
            self.assertEqual(isolated_descent(net,parts),expected)


class RouteRetry(TestCase):
    def test_closed_loop_drives_the_longer_branch(self):
        from rollout import run
        from scenarios import Case, start
        from scene import Scene
        net,s=fork(1,1)
        first=start(complex(s.x,s.y),7,1,complex(s.gx,s.gy),s.gz)
        result=run(Case(0,'fork',first,[],Scene(net)),'johnny')
        self.assertTrue(result['arrived'],result)
        self.assertEqual(result['contact_count'],0)
        self.assertFalse(result['nearest'] or result['intervention'])

    def test_trackable_sibling_survives_a_shared_continuation(self):
        for axis in (1,1j,-1,-1j):
            for side in (1,-1):
                with self.subTest(axis=axis,side=side):
                    net,s=fork(axis,side)
                    self.assertIsNone(next(alternatives(net,s,29,retry=False),None))
                    with patch.object(net,'search',wraps=net.search) as search:
                        road,plan=select(net,s,29)
                    retries=[c for c in search.call_args_list if c.kwargs.get('deviate')]
                    self.assertEqual(len(retries),1)
                    self.assertEqual([v[0] for v in retries[0].kwargs['deviate']],[1,2,4,5])
                    self.assertEqual([v[0] for v in plan['parts']],[1,3,4,5])
                    self.assertEqual(road.goal,150*axis)
                    self.assertEqual(plan['pin'],[s.gx,s.gy,s.gz])
                    self.assertLessEqual(max(map(abs,road.k)),.129)

    def test_retry_preserves_closures_budget_and_access_restrictions(self):
        net,s=fork(1,1)
        for avoid in ((3,),(4,),(5,)):
            with self.assertRaises(ValueError):
                select(net,s,29,avoid)
        self.assertIsNone(next(alternatives(net,s,29,budget=231),None))
        with patch.object(net,'search',wraps=net.search) as search:
            road,plan=select(net,s,29,(2,))
            self.assertEqual(search.call_count,1)
            self.assertIn(3,road.ids)
        net.lanes[3].access_only=True
        with self.assertRaises(ValueError):
            select(net,s,29)

    def test_departure_can_target_a_proven_kerb_runout(self):
        net=Network([street(1,[0,160])])
        for side in (1,-1):
            for miss in (3.55,3.7,4.7):
                s=pose(20+10j,1,120+side*miss*1j)
                ports=exits(net,s)
                self.assertTrue(ports)
                for p,f,key in ports:
                    road,plan=select(net,pose(p,f,complex(s.gx,s.gy)),29)
                    self.assertEqual(road.goal,complex(s.gx,s.gy))
                    self.assertEqual(plan['kerb_bound'],1.25 if miss>3.55 else None)

    def test_facing_backwards_requires_a_turn_before_the_kerb_approach(self):
        net=Network([street(1,[0,160])])
        for goal in (120+4.7j,120-4.7j):
            s=pose(20,-1,goal)
            with self.assertRaisesRegex(ValueError,'departure manoeuvre required'):
                select(net,s,29)
            ports=exits(net,s)
            self.assertTrue(ports)
            for p,f,key in ports:
                self.assertEqual((f,key),(1,1))
                road,plan=select(net,pose(p,f,goal),29)
                self.assertEqual(road.goal,goal)
                self.assertEqual(plan['kerb_bound'],1.25)

    def test_access_port_preserves_turnaround_and_runway_guards(self):
        net=Network([street(1,[0,150])])
        s=pose(90+8j,1,120+4.7j)
        ports=exits(net,s)
        self.assertTrue(ports)
        self.assertTrue(all(120-p.real>=25+1.28 for p,_,_ in ports))
        with self.assertRaises(Disconnected):
            exits(net,s,required=1)
        for goal in (120+5.2j,145+4.7j):
            with self.assertRaises(Disconnected):
                exits(net,pose(20+8j,1,goal))
        for kwargs in (dict(width=4.),dict(flags=49)):
            with self.assertRaises(Disconnected):
                exits(Network([street(1,[0,150],**kwargs)]),s)
        s.gz+=6
        with self.assertRaises(UnsupportedPin):
            exits(net,s)

    def test_kerb_fallback_cannot_bypass_a_disconnected_strict_lane(self):
        net=Network([street(1,[0,160]),street(2,[4.7j,160+4.7j])])
        s=pose(20-13j,1,120+4.7j)
        with self.assertRaises(Disconnected):
            exits(net,s)


class SurveyedRouteCost(TestCase):
    def test_one_verified_onward_retry_with_local_fallback(self):
        from dataclasses import replace
        from engine import shorter_entry
        from scenarios import fixture
        s=replace(fixture(2,'clear').start,x=0,y=0,gx=500,gy=0)
        ports=[(3+1j,1,1),(8-3j,-1,2),(40,-1,3)]
        steps=[(1,0,[(3+1j,1)])]
        other=[(1,0,[(8-3j,-1)])]
        def choose(cost):
            return shorter_entry(None,s,29,None,ports,{1:cost,2:960,3:860},steps,1)
        with patch('engine.turnaround',return_value=(other,2)) as turn, \
             patch('engine.select',return_value=(SimpleNamespace(end=990),dict(parts=[(2,5,90)]))) as select:
            self.assertEqual(choose(1280),(steps,1))
            turn.assert_not_called()
            self.assertEqual(choose(3300),(other,2))
            self.assertEqual(turn.call_args.args[2],[ports[1]])
            self.assertEqual(select.call_args.args[1].gx,500)
            select.side_effect=ValueError('untrackable')
            self.assertEqual(choose(3300),(steps,1))
