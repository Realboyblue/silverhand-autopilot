import unittest
from unittest.mock import patch
from dataclasses import replace
from rollout import run,Clock,support_loss
from scenarios import fixture
from routes import opposing,select
from sensors import Body,overlap,beam,contact_motion
from intent import tour


class Headless(unittest.TestCase):
    def test_follow_lead_to_parallel_stop_without_passing(self):
        from scenarios import Case, Network, Scene, start
        for side in (-1,1):
            lanes=[]
            for i in (0,1):
                y=5*i*side
                lanes.append(dict(id=i+1,width=5,flags=17,group=2,exits=[],incoming=[],
                    points=[[0,y,7],[250,y,7]][::1-2*i],
                    polygon=[[x,y+d] for x,d in ((0,-2.5),(250,-2.5),(250,2.5),(0,2.5))]))
            case=Case(42,'park',start(20,7,1,172+5j*side,7),
                      [Body(1,54,1,7.42,15)],Scene(Network(lanes)))
            outcome=run(case,'johnny',25)
            self.assertTrue(outcome['arrived'],outcome)
            self.assertFalse(outcome['collision'])
            self.assertLessEqual(outcome['miss'],4.)

    def test_motorcycle_brakes_for_pin_before_parallel_runout(self):
        from pilot import parallel_stop_limit
        case=fixture(4,'clear')
        # Supply the paired reference directly to isolate tracking.
        first=replace(case.start,x=0.,y=0.,fx=1.,fy=0.,gx=100.,gy=5.,mass=380)
        road,plan=select(case.scene.net,replace(first,gx=102.45,gy=0.),37,bike=True)
        road.goal=100+5j
        road.stop_bound=1.25
        with patch('engine.select',return_value=(road,plan)), \
                patch('pilot.parallel_stop_limit',wraps=parallel_stop_limit) as limit:
            out=run(replace(case,start=first,bike=True),'full',limit=16)
        self.assertTrue(limit.called)
        self.assertTrue(out['completed'] and out['arrived'],out)
        self.assertLessEqual(out['miss'],4.)

    def test_johnny_uses_verified_moving_pass_without_raising_cruise(self):
        from challenges import make
        from lattice import Planner
        from sector import Sectors
        case=make(7120501,'consecutive_pass',1)
        with patch.object(Planner,'moving_pass',return_value=None), \
                patch.object(Planner,'open_flank',lambda p,s,i,e,choices,best:best):
            follow=run(case,'johnny',sectors=Sectors())
        trip=run(case,'johnny',sectors=Sectors())
        self.assertTrue(follow['arrived'] and trip['arrived'])
        self.assertEqual(trip['contact_count'],0)
        self.assertEqual(trip['sectors']['moving_passes'],2)
        self.assertLess(trip['time'],follow['time'])

    def test_gap_measurement_is_terminal_only(self):
        s=replace(fixture(7,'lead').start,x=0.,y=0.,fx=0.,fy=1.,z=.42)
        class Gap:
            def ground(self,p,z):
                return 0. if p.real<=-.12 or p.real>=.36 else -999.
        self.assertEqual(support_loss(Gap(),s,2.5,1.04),
                         dict(kind='missing',delta_z=None,left_cm=12,right_cm=36,
                              front_cm=None,rear_cm=None))
        case=fixture(8,'clear')
        ground=case.scene.ground
        def missing(p,z,*args,**kwargs):
            if abs(p-complex(case.start.x,case.start.y))>8:
                return -999.
            return ground(p,z,*args,**kwargs)
        with patch.object(case.scene,'ground',side_effect=missing):
            out=run(case)
        self.assertEqual(out['reason'],'off deck')
        self.assertEqual(out['support_loss']['kind'],'missing')
        self.assertFalse(out['arrived'] or out['nearest'])

    def test_repeat_does_not_mutate_world_or_touch_game(self):
        case=fixture(1,'lead')
        p=case.bodies[0].p
        with patch('pathlib.Path.open',side_effect=AssertionError('real IO')):
            first=run(case)
            self.assertEqual(first,run(case))
        self.assertTrue(first['arrived'])
        self.assertEqual(case.bodies[0].p,p)
        self.assertEqual(first['passes'],1)

    def test_obstacle_does_not_change_pin(self):
        case=fixture(2,'block')
        out=run(case,limit=14)
        self.assertFalse(out['arrived'] or out['nearest'] or out['collision'])
        self.assertGreater(out['miss'],60)

    def test_immediate_cancel(self):
        out=run(fixture(3,'takeover'))
        self.assertTrue(out['intervention'])
        self.assertLess(out['time'],2.25)
        self.assertFalse(out['arrived'])

    def test_multi_point(self):
        out=run(fixture(0,'turnaround'))
        self.assertGreater(out['reverse'],10)
        self.assertTrue(out['arrived'])
        self.assertEqual(out['changes'],1)

    def test_different_deck(self):
        result=run(fixture(4,'unreachable'))
        self.assertFalse(result['arrived'] or result['nearest'])
        self.assertEqual(result['path'],0)

    def test_virtual_schedule(self):
        clock=Clock()
        future=clock.submit(sum,[2,5])
        self.assertFalse(future.done())
        clock.t=.13
        self.assertEqual(future.result(),7)

    def test_contact_oracle(self):
        b=Body(2,4+0j,1j,.5)
        self.assertFalse(overlap(0,1,2.5,1,b))
        self.assertTrue(overlap(1,1,2.5,1,b))
        self.assertAlmostEqual(beam(0,10,b),.301)
        self.assertGreater(beam(0,-10,b),1)

    def test_impact_axis_does_not_confuse_a_sideswipe_with_a_head_on(self):
        s=replace(fixture(0,'clear').start,x=0.,y=0.,vx=16.,vy=1.,fx=1.,fy=0.)
        b=Body(1,4.8,1.,.42,velocity=-8.)
        def motion():
            return contact_motion(s,b,2.5,1.04)
        self.assertEqual(motion()['normal_mps'],24.)
        b.p=2j
        self.assertEqual(motion()['normal_mps'],1.)
        b.p=-2j
        self.assertEqual(motion()['normal_mps'],0.)
        b.p=0j
        self.assertIsNone(motion()['normal_mps'])
        b.p=4.8
        b.velocity=16+1j
        self.assertEqual(motion()['relative_mps'],0.)

    def test_no_pass_into_oncoming(self):
        c=fixture(0,'oncoming')
        road,_=select(c.scene.net,c.start,22)
        self.assertTrue(road.opposing[1])
        self.assertFalse(road.opposing[-1])
        self.assertFalse(run(c)['collision'])

    def test_touring(self):
        c=fixture(6,'clear')
        current=replace(c.start,gx=0,gy=0,gz=0)
        dest,lane=tour(c.scene.net,current)
        self.assertEqual(current.gx,0)
        self.assertGreater(dest.gx,100)
        self.assertEqual(lane,2)

    def test_rays_see_overhang_and_ignore_people_in_vehicle_gap(self):
        from sensors import Sensor
        case=fixture(1,'clear')
        s=replace(case.start,x=0,y=0,fx=1,fy=0)
        def check(pos,kind=0):
            sensor=Sensor(case.scene,[Body(1,pos,1,.42,kind=kind)])
            sensor.observe(s)
            return sensor.world.split()[-2:]
        self.assertEqual(check(13+3j),['1','0'])
        self.assertEqual(check(-22-3j),['1','1'])
        self.assertEqual(check(9-3j,2),['1','1'])

    def test_active_pursuit_distinct_from_police_traffic(self):
        from sensors import Sensor
        from pursuit import interceptors,exposure,roadblock
        from traffic import World
        from lattice import Curve
        from types import SimpleNamespace
        case=fixture(1,'clear')
        s=replace(case.start,x=0,y=0,fx=1,fy=0,seq=1,vx=8.)
        road,_=select(case.scene.net,s,22)
        road.ids=[1]*14+[2]*(road.end-13)
        for fault in ('','pursuit'):
            world=World()
            sensor=Sensor(case.scene,[Body(1,18+2j,1,.42,kind=1)],fault)
            sensor.observe(s)
            world.refresh(s,sensor.world)
            threats=interceptors(world,s)
            self.assertEqual(len(threats),int(bool(fault)))
            self.assertTrue(world.tracks['1'].police)
            self.assertFalse(interceptors(world,replace(s,t=2)))
        path=Curve(0,0,0,1.6,15,0)
        self.assertGreater(exposure(road,0,path,s,threats),
            exposure(road,0,replace(path,goal=-1.6),s,threats))
        self.assertEqual(roadblock(case.scene.net,SimpleNamespace(i=0,road=road),s,threats),2)

    def test_interception_closed_loop(self):
        score=run(fixture(0,'pursuit'))
        self.assertGreater(score['path'],25)
        self.assertFalse(score['intervention'])

    def test_long_departure_uses_connected_survey(self):
        from departure import bounds,plan
        from surface import Surface
        s=replace(fixture(1,'bike').start,x=0,y=0,z=.42,fx=1,fy=0)
        ports=[(45+0j,1,7)]
        a,n,m,h=bounds(s,ports)
        self.assertLessEqual(n*m,5600)
        job=f'1 1 {a.real} {a.imag} .42 {n} {m} {h}'
        def grid(block):
            cells=['-999' if block and 14<a.real+(i%n)*h<18 else '0 0 0'
                   for i in range(n*m)]
            t=Surface([job]+cells+[job])
            t.clear=t.distances(t.blocked)
            return t
        steps,lane=plan(grid(False),s,ports,True)
        self.assertEqual(lane,7)
        self.assertGreater(len(steps),20)
        with self.assertRaises(ValueError):
            plan(grid(True),s,ports,True)

    def test_avoid_cutting_back_in_front_of_moving_queue_at_stop(self):
        for case,seed,mode in [('congestion',1,'precision'),('gap',16,'johnny'),('gap',42,'full')]:
            result=run(fixture(seed,case),mode)
            self.assertTrue(result['arrived'],result)
            self.assertFalse(result['collision'])

    def test_pin_loss_removes_power_and_keeps_original_gate(self):
        case=replace(fixture(13,'clear'),fault='pinloss')
        trace=[]
        result=run(case,trace=trace)
        self.assertTrue(result['arrived'],result)
        self.assertLessEqual(result['miss'],4.)
        brake=[step for step in trace if step[0]>=result['pin_loss']+.001]
        self.assertTrue(brake)
        self.assertTrue(result['physical_stop'] and result['completed'])
        probe=[row for row in brake if row[-1] in ('check-park','arrived')]
        self.assertGreaterEqual(probe[-1][0]-probe[0][0],.65)
        self.assertEqual(probe[-1][-1],'arrived')
        self.assertTrue(all(not any(row[5:9]) and abs(row[4])<.05 for row in probe))
        self.assertTrue(all(row[5]==row[6]==0 and (row[7] or row[8]) for row in brake
                            if row[-1] not in ('check-park','arrived')))

    def test_terminal_brake_ownership_and_probe_gate(self):
        from terminal_brake import braking,permitted,parked
        self.assertTrue(permitted((5,0,0),(0,0,0),7.9))
        self.assertFalse(permitted((5,0,0),(0,0,0),8.))
        self.assertFalse(permitted((5,0,0),(0,0,2),1.))
        self.assertEqual(braking(4,0),(0,0,.72,0))
        self.assertEqual(braking(.21,3),(0,0,0,1))
        self.assertEqual(braking(.21,700),(0,0,0,1))
        self.assertEqual(braking(.01,4,neutral=True),(0,0,0,0))
        self.assertTrue(parked((4,0,0),(0,0,2),.049))
        for goal,planar in (((0,0,0),0),((4,0,0),.05),((4.01,0,0),0),((1,0,2.01),0)):
            self.assertFalse(parked(goal,(0,0,0),planar))

    def test_physical_stop_without_ack_is_not_completion(self):
        case=replace(fixture(13,'clear'),fault='pinloss')
        trace=[]
        with patch('engine.Trip.park_ack',return_value=False):
            result=run(case,limit=12,trace=trace)
        self.assertTrue(result['physical_stop'])
        self.assertFalse(result['arrived'] or result['completed'] or result['nearest'])
        self.assertEqual(trace[-1][-1],'park-wait')
        self.assertNotIn('arrived',[row[-1] for row in trace])

    def test_reset_during_probe_rechecks_stop_and_neutral(self):
        from engine import Trip
        case=replace(fixture(13,'clear'),fault='pinloss')
        trace=[]
        tick=Trip.tick
        def interrupt_once(trip,s,*args):
            if trip.park_last is not None and not hasattr(trip,'interrupted_at'):
                trip.interrupt(s)
            return tick(trip,s,*args)
        with patch.object(Trip,'tick',interrupt_once):
            result=run(case,trace=trace)
        self.assertTrue(result['arrived'] and result['completed'])
        start=next(i for i,row in enumerate(trace) if row[-1]=='check-park')
        self.assertEqual(trace[start+1][5:],(0,0,0,1,'park-rest'))
        resume=next(row for row in trace[start+2:] if row[-1]=='check-park')
        self.assertGreaterEqual(resume[0]-trace[start+1][0],.55)
        self.assertGreaterEqual(trace[-1][0]-resume[0],.65)

    def test_downhill_creep_is_not_arrival(self):
        trace=[]
        steep=run(fixture(1,'descent'),trace=trace)
        self.assertIn('pin_loss',steep)
        self.assertEqual(steep['reason'],'ownership')
        self.assertGreater(steep['time']-steep['hill_hold'],3)
        hold=[row for row in trace if row[0]>=steep['hill_hold']+.001]
        self.assertTrue(hold)
        self.assertTrue(all(row[5:]==(0,0,0,1,'hill-hold') for row in hold))
        self.assertFalse(steep['completed'] or steep['physical_stop'])
        self.assertFalse(steep['arrived'] or steep['nearest'])
        shallow=run(fixture(2,'descent'))
        self.assertTrue(shallow['arrived'] and shallow['completed'])
