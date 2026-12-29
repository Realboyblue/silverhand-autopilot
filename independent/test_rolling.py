import random
import unittest
from types import SimpleNamespace
from path import Path
from corridor import Corridor,Row,speed_limit,stopping
from lattice import Body,Planner,contact
from sim import simulate


class RollingTests(unittest.TestCase):
    def test_departure_around_curve_requires_visible_aligned_lead_and_clear_flank(self):
        from lattice import Curve,Option
        from traffic import Actor
        for veto in ('', 'stale', 'missing', 'gap', 'moving', 'crossing', 'deck', 'police'):
            road=Path([0,130],29)
            road.deck=[0.]*len(road.p)
            road.f[37]=.8-.6j
            c=Corridor(road,road.end)
            pl=Planner(c,29)
            s=SimpleNamespace(planar=1 if veto=='moving' else 0,t=1.)
            c.world.gaps[-1]=2 if veto=='gap' else 4
            c.world.observed=set() if veto=='missing' else {'lead'}
            u=road.f[37]
            car=Actor(37,5*u if veto!='crossing' else 5j,u,4 if veto=='deck' else .42,
                      veto=='police',.6 if veto=='stale' else .95,.1)
            c.world.tracks={'lead':car}
            pl.waiting={'lead':0}
            pl.best=Option(Curve(0,3.65,0,3.65,11,0),0,0,0,'split',0,9)
            pl.observe(s,0)
            self.assertEqual(bool(pl.waiting),bool(veto),veto)
            self.assertFalse(pl.passed)

    def test_close_lead_inside_winding_fork(self):
        from lattice import Curve
        from traffic import Actor
        for side in (1,-1):
            road=Path([0,100,200],29)
            road.split={side:[120]*len(road.p)}
            c=Corridor(road,road.end)
            planner=Planner(c,29)
            s=SimpleNamespace(planar=7,z=.42)
            lead=Actor(8,7,1,.42,False,1.,.1)
            c.world.tracks={'lead':lead}
            curve=Curve(0,0,0,side*3.65,16,2)
            self.assertTrue(planner.return_reserved(s,0,0,curve))
            road.k=[side*.03]*len(road.p)
            self.assertFalse(planner.return_reserved(s,0,0,curve))
            lead.velocity=1
            self.assertTrue(planner.return_reserved(s,0,0,curve))
            lead.velocity=7
            road.split={}
            self.assertTrue(planner.return_reserved(s,0,0,curve))

    def test_stationary_evidence_requires_consecutive_visible_samples(self):
        from traffic import World
        w=World()
        def see(n,speed=0,visible=True):
            s=SimpleNamespace(seq=4*n,t=n/8)
            car=f"v -4.5 -2.65 .42 {speed} 0 0 1 0 0" if visible else ""
            w.refresh(s,f"{s.seq} {s.t} 0 0 .42 1 0 0 "+("0 "*15)+car)
            return w.tracks['v'].still_s
        for n in range(1,20):
            self.assertAlmostEqual(see(n),(n-1)/8)
        see(20,visible=False)
        self.assertEqual(see(21),0.)
        self.assertEqual(see(22),.125)
        self.assertEqual(see(24),0.)
        self.assertEqual(see(25,speed=.5),0.)
        self.assertEqual(see(26),0.)

    def test_off_centre_departure_clears_tail_before_turning(self):
        from traffic import Actor
        from cmath import exp
        for side in (-1,1):
            c=Corridor(Path([0,120],29),120)
            pose=SimpleNamespace(x=0,y=.4*side,z=.42,planar=0,t=1,fx=1,fy=0)
            for j in range(2,87,3):
                c.rows[j]=Row(j,1,[(0,0)]*9)
            car=Actor(-4.4+3.05j*side,0j,exp(-.114j*side),.42,False,1,0.,still_s=3)
            c.world.tracks[1]=car
            c.world.observed={1}
            def plan(race):
                p=Planner(c,29 if race else 22)
                p.race=race
                return p.plan(pose,0,pose.y,0,0)
            self.assertEqual(plan(False).limit,0)
            choice=plan(True)
            self.assertEqual(choice.limit,1)
            self.assertEqual(choice.curve.offset(4),pose.y)
            self.assertEqual(choice.curve.offset(30),0)
            car.police=True
            self.assertEqual(plan(True).limit,0)
            car.police=False
            c.transient=[(3+.4j*side,.65)]
            self.assertEqual(plan(True).limit,0)

    def test_flank_release_requires_civilian_clearance_and_walking_speed(self):
        from lattice import Curve
        planner=Planner(Corridor(Path([0,120],29),120),29)
        pose=SimpleNamespace(x=10.,y=0.,z=.42,planar=0,t=2,fx=1,fy=0)
        bands=[(j,[(-4,4,0.)],.02) for j in (12,15,19,24,29)]
        car=Body(5.5-2.65j,0j,.9935+.1135j,.42,2.75,1.16,0.,.01,True)
        curve=Curve(10,0,0,0,18,0)
        def speed():
            return planner.assess(pose,10,0,curve,bands,{i:[car] for i in range(4)}).limit
        self.assertEqual(speed(),0.)
        planner.civilian_weight=.6
        self.assertEqual(speed(),1.)
        pose.planar=2.
        self.assertEqual(speed(),0.)
        pose.planar=0.
        planner.waiting[1]=True
        self.assertEqual(speed(),0.)

    def test_rear_quarter_creep_keeps_full_body_and_protected_clearances(self):
        from dataclasses import replace
        from lattice import objects
        from traffic import Actor
        car=Actor(-4.5-2.65j,0j,.9935+.1135j,.42,False,1.,0.,still_s=3)
        world=SimpleNamespace(tracks={},observed={1})
        scene=SimpleNamespace(world=world,hits={},transient=[])
        def body(a):
            world.tracks[1]=a
            return next(objects(scene,SimpleNamespace(t=1.)))
        def hit(*actors,creep=True,q=1):
            return contact(0,q,1,.42,0,.7,actors,2.8,1.25,creep=creep)[0]
        rear=body(car)
        self.assertTrue(hit(rear,creep=False))
        self.assertFalse(hit(rear))
        self.assertTrue(hit(rear,q=-1))
        self.assertTrue(hit(rear,q=1-.1j))
        for changes in (dict(police=True),dict(velocity=.01j),dict(stamp=.97),dict(still_s=2),
                        dict(pos=car.pos+.1j),dict(error=.05),dict(pos=-car.pos)):
            other=body(replace(car,**changes))
            self.assertTrue(hit(other,creep=False),changes)
            self.assertTrue(hit(rear,other),changes)
        self.assertTrue(hit(rear,body(replace(car,pedestrian=True,pos=3+1j))))
        world.observed.clear()
        self.assertTrue(hit(body(car)))

    def test_static_index_matches_unfiltered_sweep_and_clearance(self):
        import cmath
        from lattice import nearby,StaticStrip
        rng=random.Random(913)
        for _ in range(200):
            axis=cmath.exp(1j*rng.uniform(-3.14,3.14))
            center=complex(rng.uniform(-2000,2000),rng.uniform(-2000,2000))
            road=SimpleNamespace(p=[center],f=[axis])
            bodies=[Body(center+cmath.rect(rng.uniform(2,19),rng.uniform(-3.14,3.14)),
                         0,1,rng.uniform(0,5),.19,.19,.08,0) for _ in range(30)]
            bodies.append(Body(center+5*axis,-3*axis,axis,0,2.75,1.16,.1,.2))
            indexed=nearby(road,0,0,bodies)[0]
            self.assertIsInstance(indexed,StaticStrip)
            for _ in range(8):
                f=cmath.exp(1j*rng.uniform(-3.14,3.14))
                p=center+complex(rng.uniform(-6,6),rng.uniform(-6,6))
                q=p+f*complex(rng.uniform(0,12),rng.uniform(-3,3))
                args=p,q,f,rng.uniform(-2,4),.2,1.3
                size=rng.uniform(1,3),rng.uniform(.5,2)
                self.assertEqual(contact(*args,bodies,*size),contact(*args,indexed,*size))

    def test_kerb_probes_keep_forward_range_and_observer_budget(self):
        road=Path([0,120],24)
        road.kerb_bound=1.25
        road.deck=[0]*121
        for left in range(1,45):
            c=Corridor(road,120)
            requests=[]
            c.sensor=SimpleNamespace(request=requests.append)
            c.ask(SimpleNamespace(seq=5,epoch='1',planar=12.),120-left)
            tags=requests[0][3:-1:5]
            self.assertLessEqual(len(tags),16)
            self.assertIn(120,tags)
            if left<=40:
                for tag in tags:
                    if 0<=tag<=120:
                        self.assertIn(-tag-1,tags)

    def test_restart_beside_lead_requires_room_to_return(self):
        from lattice import Curve
        planner=Planner(Corridor(Path([0,120],24),120),24)
        planner.c.world.tracks={'lead':object()}
        s=SimpleNamespace(planar=0.)
        for side in (-1,1):
            e=3.1*side
            bands=[(14,[(-6.4,6.4,0)],.1),(19,[(-1.6,1.6,0)],.1)]
            inward=SimpleNamespace(room=2.18,curve=Curve(0,e,0,0,16,0))
            self.assertTrue(planner.pinched_restart(s,0,e,bands,inward))
            self.assertFalse(planner.pinched_restart(s,0,e,bands[:1],inward))
            inward.room=86
            self.assertFalse(planner.pinched_restart(s,0,e,bands,inward))

    def test_dense_kerb_footprint_checks_ground_at_actual_position(self):
        from terminal import measured_support
        road=Path([0,120],24)
        road.kerb_bound=1.25
        road.deck=[0]*121
        c=Corridor(road,120)
        c.token=8
        requests=[]
        c.sensor=SimpleNamespace(request=requests.append)
        for seq in (10,16,22):
            s=SimpleNamespace(seq=seq,epoch='1',t=1.,planar=0.,z=.42)
            c.ask(s,117)
            tags=requests[-1][3:-1:5]
            self.assertLessEqual(len(tags),16)
            a=[1,seq,8]
            for tag in tags:
                a.extend([tag,1]+[0,0]*9)
            self.assertTrue(c.accept(s,' '.join(map(str,a+[seq,8]))))
        self.assertEqual(len(c.terminal[-3].ground),36)
        self.assertIn(-3,measured_support(c,s,-3-.4j,0))
        c.terminal[-3].ground[15]=(-998.,0)
        self.assertEqual(measured_support(c,s,-3-.4j,0),{})

    def test_settled_goal_not_latched_by_braking_reserve(self):
        for reason in ('edge','body','goal'):
            planner=Planner(Corridor(Path([0,120],24),120),24)
            planner.swaps=[105]*4
            for j in range(8):
                planner.commit(SimpleNamespace(t=j*.1,planar=0.),112,
                    SimpleNamespace(curve=SimpleNamespace(goal=1.),room=7.2,limit=5,reason=reason))
            self.assertEqual(bool(planner.swaps),reason!='goal')

    def test_turn_across_adjacent_vehicle(self):
        from traffic import Actor
        from math import isinf
        r=Path([0,60,76-16j,76-80j],24)
        r.junction=[0]*(r.end+1)
        p=Planner(Corridor(r,r.end),24)
        s=SimpleNamespace(t=1,z=.42)
        a=Actor(48-5j,5,1,.42,False,1,.1)
        p.c.world.tracks[1]=a
        self.assertLess(p.merging_limit(s,33),12)
        a.height+=6
        self.assertTrue(isinf(p.merging_limit(s,33)))
        a.height=.42
        a.pos=48+5j
        self.assertTrue(isinf(p.merging_limit(s,33)))
        a.pos=48-5j
        a.heading=-1
        self.assertTrue(isinf(p.merging_limit(s,33)))

    def test_stopped_heading_correction_requires_open_road(self):
        p=Planner(Corridor(Path([0,120],20),120),20)
        s=SimpleNamespace(x=10.3,y=.265,z=.42,planar=0,t=2,fx=.995,fy=-.096)
        bands=[(j,[(-3.6,1.6,0.)],.08) for j in (12,15,19,24,29)]
        def options(*actors):
            boxes={i:list(actors) for i in range(4)}
            return list(p.realign(s,10,.265,-.096,bands,boxes))
        self.assertTrue(options())
        self.assertFalse(options(Body(16,0,1,.42,.5,.5,.1,0)))
        p.waiting[1]=True
        self.assertFalse(options())
        p.waiting.clear()
        s.planar=1.
        self.assertFalse(options())
        s.planar=0.
        p.c.road.k=[.125]*121
        self.assertFalse(options())

    def test_horizon(self):
        for age,d,v in [(0,43.57,18.50),(.085,46.93,17.64),(.1,47.53,17.49),(.5,64.28,13.78)]:
            self.assertAlmostEqual(stopping(20,age),d,2)
            self.assertAlmostEqual(speed_limit(38,age),v,2)
        rng=random.Random(79)
        for _ in range(1000):
            v=rng.uniform(.01,40)
            args=rng.random(),rng.uniform(.1,.5),rng.uniform(3,8),rng.uniform(0,8)
            age,lag,b,a=args
            self.assertAlmostEqual(speed_limit(stopping(v,*args),age,b,a,lag),v)
        for x in [float('nan'),-1,0]:
            self.assertEqual(speed_limit(20,brake=x),0)

    def test_geometry(self):
        cells=[(.16*i,.1) for i in range(9)]
        self.assertEqual(Row(3,0,cells).bounds(.64,.4,0)[:2],(-3.2,3.2))
        cells[6]=(1.2,.1)
        self.assertEqual(Row(3,0,cells).bounds(.64,1.,0)[1],1.6)
        c=Corridor(Path([0j,80],18),80)
        c.token=109
        s=SimpleNamespace(seq=10,epoch='4',t=1,z=.42)
        raw='4 5 109 2 .93 '+('0 0 '*9)+'10 109'
        self.assertTrue(c.accept(s,raw))
        self.assertFalse(c.accept(s,raw))
        self.assertEqual(len(c.sections(s,0,0)),1)
        c.rows[26]=Row(26,1,[(0,0)]*9)
        self.assertEqual(len(c.sections(s,0,0)),1)
        s.t=2
        self.assertFalse(c.sections(s,0,0))
        c.ready=-1
        s.t=1
        for wrong in (raw[:-4],raw.replace('109','123'),raw.replace('4 5','3 5'),raw.replace('0 0','nan 0')):
            self.assertFalse(c.accept(s,wrong))

    def test_edge_refinement_preserves_retreat_and_budget(self):
        c=Corridor(Path([0,120],22),120)
        c.token=15
        c.refine=True
        requests=[]
        c.sensor=SimpleNamespace(request=requests.append)
        for seq,parking,velocity in ((1,False,7.),(9,True,0.)):
            s=SimpleNamespace(seq=seq,epoch='1',t=seq/30,x=0,y=0,z=.42,
                              planar=velocity,fx=1,fy=0,fz=0)
            c.parking=parking
            c.ask(s,0)
            values=requests[-1]
            self.assertLessEqual(len(values),84)
            response=values[:3]
            for tag in values[3:-1:5]:
                response.extend((tag,s.t,*([0,0]*9)))
            response.extend((s.seq,c.token))
            self.assertTrue(c.accept(s,' '.join(map(str,response))))
            for j in (2,5):
                self.assertEqual(len(c.rows[j].ground),36)
            if parking:
                self.assertTrue(c.reverse_support(s,0.))
                self.assertGreaterEqual(max(c.sections(s,0,0))[0],14)
            else:
                self.assertGreaterEqual(max(c.sections(s,0,0))[0],32)

    def test_crossing(self):
        walker=Body(1-5j,10j,1j,0,.4,.4,.1,.4)
        self.assertTrue(contact(0,2,1,0,0,1,[walker],2.7,1.2)[0])
        self.assertFalse(contact(0,2,1,6,0,1,[walker],2.7,1.2)[0])

    def test_traffic(self):
        for lag in (.18,.27,.36):
            for scene in ([],[(27,0),(42,0),(57,0)],[(32,3)]):
                outcome,t,p,clear,peak=simulate(scene,delay=lag)
                self.assertEqual(outcome,'arrived')
                self.assertGreater(clear,.35)
                self.assertGreater(peak,20)
        outcome,t,p,clear,peak=simulate([(36,0),(36+4j,0),(36-4j,0)],seconds=9)
        self.assertEqual(outcome,'timeout')
        self.assertGreater(clear,1)
        self.assertLess(p.real,31)

    def test_corner(self):
        result=simulate(road=Path([0j,65,80+15j,80+80j],24))
        self.assertEqual(result[0],'arrived')

    def test_approach_keeps_pin(self):
        r=Path([0,60,65,65-6.2j],20)
        self.assertEqual(r.goal,65-6.2j)
        self.assertLess(abs(r.p[-1]-r.goal),2.2)
        self.assertLess(abs(r.k[-5]),.06)

    def test_radius_and_heading(self):
        r=Path([0,100],20)
        with self.assertRaises(ValueError):
            r.project(12+5.15j,1,10)
        self.assertEqual(r.project(12+5.15j,1,10,radius=5.85)[0],12)
        with self.assertRaises(ValueError):
            r.project(12+5.15j,-1,10,radius=5.85)

    def test_escape_needs_departure(self):
        c=Corridor(Path([0,120],20),120)
        planner=Planner(c,20)
        s=SimpleNamespace(x=12,y=0,z=.42,planar=0,t=2,fx=1,fy=0)
        for j in range(14,65,3):
            c.rows[j]=Row(j,2,[(0,0)]*9)
        self.assertIsNotNone(planner.successor(s,12,12,1,2.5))
        c.transient=[(17+1j*y,1) for y in range(-6,7,2)]
        self.assertIsNone(planner.successor(s,12,12,1,2.5))

    def test_recovery_cannot_commit_to_reserved_oncoming_lane(self):
        from lattice import Curve
        c=Corridor(Path([0,120],20),120)
        planner=Planner(c,20)
        s=SimpleNamespace(x=12,y=0,z=.42,planar=0,t=2,fx=1,fy=0)
        for j in range(14,65,3):
            c.rows[j]=Row(j,2,[(0,0)]*9)
        planner.targets=lambda start,*args: [Curve(start,0,0,3.65,24,0)]
        self.assertIsNotNone(planner.successor(s,12,12,1,2.5))
        c.road.opposing={1:[24]}
        self.assertIsNone(planner.successor(s,12,12,1,2.5))

    def test_delayed_neutral_does_not_renew(self):
        from unittest.mock import Mock,patch,call
        from pathlib import Path as File
        from pad import session
        for expires in (True,False):
            conn,pad=Mock(),Mock()
            conn.recv.side_effect=[b'2 10.06 0 1 0 0',b'3 10.105 0 .6 0 0',
                                   b'4 10.14 0 .4 0 0',b'']
            frames=[[str(n),'1','car']+['0']*21+[str(n)] for n in range(1,5)]
            clock=[10.,10.09,10.31 if expires else 10.11,10.15]
            with (patch('pad.read_frame',side_effect=frames),
                  patch('pad.time.monotonic',side_effect=clock),
                  patch.object(File,'exists',return_value=False),
                  patch.object(File,'read_text',return_value='9999999999'),
                  patch.object(File,'glob',return_value=[File('/sys/class/input/js0')])):
                if expires:
                    with self.assertRaisesRegex(ValueError,'expired'):
                        session(conn,pad,Mock(),Mock(),1,2)
                    self.assertEqual(pad.emit.call_args_list,[call()])
                else:
                    session(conn,pad,Mock(),Mock(),1,2)
                    self.assertEqual(pad.emit.call_args_list,[call(),call(0,.4,0,0)])

    def test_late_trip_command_neutralises_without_renewing(self):
        from unittest.mock import Mock,patch,call
        from pathlib import Path as File
        from pad import session
        request=b'key 1 1 car 37 0 1 1 0 0 0 key'
        for outcome in ('resume','expired','manual','trip ended'):
            wire,device,host=Mock(),Mock(),Mock()
            # The two decisions after the late packet echo the reset generation.
            wire.recv.side_effect=[b'2 10.002 0 1 0 0',b'3 10.575 0 .6 0 0 1',
                                   b'4 10.59 0 .4 0 0 1',b'']
            frames=[[str(n),'1','car']+['0']*21+[str(n)] for n in range(1,5)]
            clock=[9.999,10.,10.0623,10.58,10.605 if outcome=='expired' else 10.598]
            if outcome=='manual':
                host.check.side_effect=[None,None,ValueError('manual')]
            with (patch('pad.read_frame',side_effect=frames),
                  patch('pad.time.monotonic',side_effect=clock),
                  patch.object(File,'read_bytes',side_effect=[request]*4+
                               [b'OFF' if outcome=='trip ended' else request]),
                  patch.object(File,'exists',return_value=False),
                  patch.object(File,'read_text',return_value='9999999999'),
                  patch.object(File,'glob',return_value=[File('/sys/class/input/js0')])):
                if outcome=='resume':
                    session(wire,device,host,Mock(),1,2,trip=True)
                    self.assertEqual(device.emit.call_args_list,[call(),call(0,.4,0,0)])
                else:
                    with self.assertRaisesRegex(ValueError,outcome):
                        session(wire,device,host,Mock(),1,2,trip=True)
                    self.assertEqual(device.emit.call_args_list,[call()])
                self.assertEqual(wire.send.call_args_list,[call(b'armed'),call(b'reset 1')])

    def test_body_stop_keeps_emergency_brake_at_speed(self):
        from pilot import Pilot
        from lattice import Curve,Option
        def trial(speed,reason='body'):
            driver=Pilot(Path([0,100],20),100,20)
            c=driver.c
            c.update=lambda *args:False
            c.world.stamp=1.
            c.world.seq=c.last_scan=1
            driver.last_ready=c.ready
            driver.planner.best=Option(Curve(0,0,0,0,15,0),.4,0,0,reason,0,7)
            s=SimpleNamespace(seq=1,t=1.,dt=.04,x=0,y=0,z=.42,fx=1,fy=0,fz=0,
                              vx=speed,vy=0,planar=speed,speed=speed,brake=1.)
            return driver.control(s,s,[])[1:4]
        self.assertEqual(trial(12),(0,1,0))
        self.assertEqual(trial(12,'goal'),(0,.72,0))
        self.assertEqual(trial(7),(0,.72,0))
        self.assertEqual(trial(3),(0,0,1))

    def test_scene_hitch(self):
        from pilot import Pilot
        driver=Pilot(Path([0,100],20),100,20)
        driver.c.update=lambda *args:False
        driver.c.last_scan=1
        driver.c.world.stamp=1.
        driver.c.world.seq=1
        s=SimpleNamespace(seq=4,t=1.241,dt=.04,x=12,y=0,z=.42,fx=1,fy=0,fz=0,
                          vx=20,vy=0,planar=20,speed=20,brake=0)
        self.assertEqual(driver(s,s,[]),(0,0,.72,0,'scene-brake'))
        from copy import copy
        s=copy(s)
        s.t=1.47
        self.assertEqual(driver(s,s,[]),(0,0,.72,0,'fail-stop'))
        s.speed=s.planar=0
        s.t=2
        self.assertEqual(driver(s,s,[]),(0,0,0,1,'fail-stop'))
        s.t=2.6
        with self.assertRaisesRegex(ValueError,'expired scene'):
            driver(s,s,[])

    def test_turning_departure(self):
        from traffic import Actor
        c=Corridor(Path([0,120],20),120)
        planner=Planner(c,20)
        s=SimpleNamespace(planar=7,z=0)
        planner.waiting={'van':20}
        w=c.world
        def see(y,t,velocity,observed=True):
            w.observed={'van'} if observed else set()
            w.tracks={'van':Actor(38+y*1j,velocity,1,0,False,t,.1)}
            planner.observe(s,30)
        see(-12,1,-8j)
        see(-13,1.14,-8j,False)
        self.assertIn('van',planner.waiting)
        see(-15,1.26,8j)
        self.assertIn('van',planner.waiting)
        see(-16,1.39,-8j)
        see(-17,1.52,-8j)
        self.assertFalse(planner.waiting)
        self.assertIn('van',planner.departed)
        self.assertFalse(planner.passed)

    def test_in_lane_abort_requires_visible_turn_and_full_sweep(self):
        from lattice import Curve,Option
        from traffic import Actor
        def attempt(side,*,first=4.9,last=5.9,visible=True,stamp=.87,
                    blocked=False,offset=.3,heading=.13,police=False,other=False):
            c=Corridor(Path([0,150],24),150)
            p=Planner(c,24)
            s=SimpleNamespace(x=35,y=side*offset,z=.42,planar=7,fx=1,fy=0,t=1.)
            w=c.world
            w.stamp=1.
            w.observed={'lead'} if visible else set()
            def seen(y,t):
                return Actor(45+side*y*1j,4+side*8j,.45+side*.89j,.42,police,t,.15)
            w.tracks={'lead':seen(last,1.)}
            p.waiting={'lead':30}
            p.reservations={'lead':seen(first,stamp)}
            if other:
                p.waiting['other']=30
            p.best=Option(Curve(28,.7,0,-side*3.65,20,2),15,8,0,'edge',0,12)
            if blocked:
                c.transient=[(48,1.5)]
            for j in range(37,120,3):
                c.rows[j]=Row(j,s.t,[(0,0)]*9)
            result=p.plan(s,35,s.y,-side*heading,0)
            if not p.waiting:
                self.assertEqual(p.cleared,{'lead'})
                self.assertEqual(result.curve.goal,0)
                self.assertFalse(p.passed)
            return bool(p.waiting)
        for sign in (1,-1):
            self.assertFalse(attempt(sign))
            for case in (dict(first=5.8),dict(last=5.2),dict(visible=False),dict(stamp=.5),
                         dict(blocked=True),dict(offset=1.),dict(heading=.19),dict(police=True),
                         dict(other=True)):
                with self.subTest(sign=sign,case=case):
                    self.assertTrue(attempt(sign,**case))

    def test_restart_on_clear_lane_ignores_speculative_return_bonus(self):
        for sign in (-1,1):
            c=Corridor(Path([0,120],29),120)
            c.refine=True
            s=SimpleNamespace(x=0,y=.84*sign,z=.42,planar=.5,t=1,fx=1,fy=.05*sign)
            for j in range(2,87,3):
                c.rows[j]=Row(j,1,[(0,0)]*9)
            planner=Planner(c,29)
            assess=planner.assess
            def score(*args):
                o=assess(*args)
                if o.curve.goal*sign>3:
                    o.cost-=22
                return o
            planner.assess=score
            choice=planner.plan(s,0,s.y,s.fy,0)
            self.assertEqual(choice.curve.goal,0)
            self.assertGreater(choice.room,14)

    def test_following_still_evaluates_in_lane_stop_near_strip_midpoint(self):
        # The nearby midpoint fails the follow envelope by three cm.
        # It must not suppress an already feasible exact parking line.
        for side in (-1,1):
            road=Path([0,120],29)
            road.goal=118+4.7j*side
            road.kerb_bound=1.25
            c=Corridor(road,120)
            for j in range(92,121,2):
                c.rows[j]=Row(j,1,[(0,0)]*18)
            planner=Planner(c,29)
            planner.finish_behind=lambda *args:True
            planner.stopping_offsets=lambda *args:[1.03*side]
            s=SimpleNamespace(x=90,y=0,z=.42,planar=9,t=1,fx=1,fy=0)
            choice=planner.plan(s,90,0,0,0)
            self.assertEqual(choice.reason,'goal')
            self.assertEqual(choice.curve.goal,side)

    def test_pin_alignment_charge_cannot_reward_a_truncated_edge(self):
        from lattice import Option
        road=Path([0,120],24)
        road.kerb_bound=1.25
        road.goal=120+3j
        c=Corridor(road,120)
        for j in range(116,121,2):
            c.rows[j]=Row(j,1,[(0,0)]*9)
        s=SimpleNamespace(x=114,y=1.09,z=.42,planar=0,t=1,fx=1,fy=0)
        for available in (True,False):
            planner=Planner(c,24)
            def score(s,i,e,curve,*args):
                if available and curve.goal==1.:
                    return Option(curve,5.,4.,-1.,'goal',0.,9.)
                return Option(curve,2.,2.,-3.,'edge',0.,9.)
            planner.assess=score
            result=planner.plan(s,114,s.y,0,0)
            self.assertEqual(result.reason,'goal' if available else 'edge')

    def test_no_pass_into_taper(self):
        c=Corridor(Path([0,120],21),120)
        s=SimpleNamespace(x=0,y=0,z=.42,planar=5,t=1,fx=1,fy=0)
        c.transient=[(28,.85)]
        for j in range(2,87,3):
            c.rows[j]=Row(j,1,[(0 if j<36 or abs(k)<=1 else -999,0) for k in range(-4,5)])
        choice=Planner(c,21).plan(s,0,0,0,0)
        self.assertLess(abs(choice.curve.goal),2)
        self.assertLess(choice.room,28)
        for row in c.rows.values():
            row.ground=[(0,0)]*9
        choice=Planner(c,21).plan(s,0,0,0,0)
        self.assertGreater(abs(choice.curve.goal),2.8)

    def test_half_pitch(self):
        c=Corridor(Path([0,100],21),100)
        c.token=5
        s=SimpleNamespace(seq=11,t=1,epoch='3',z=.42)
        # +/- 3.2 m hits kerbs, but a 0.5 m tracking error on road
        # is supported at the intervening +/- 2.4 m probes.
        def strip(tag,phase):
            return f'{tag} .94 '+''.join('0 0 ' if abs(1.6*k+phase)<2.6 else '.18 0 ' for k in range(-4,5))
        self.assertFalse(c.accept(s,'3 7 5 '+strip(-3,.8)+'11 5'))
        self.assertTrue(c.accept(s,'3 7 5 '+strip(2,0)+strip(-3,.8)+'11 5'))
        self.assertEqual(c.sections(s,0,.5)[0][1:3],(-2.4,2.4))

    def test_right_angle_start(self):
        from path import align_start
        for hand in (-1,1):
            pin=1+110j*hand
            road=Path(align_start([0j,1,1+12j*hand,pin],1),22)
            self.assertLess(max(map(abs,road.k)),.11)
            self.assertEqual(road.goal,pin)
            result=simulate(road=road,pose=(0j,1))
            self.assertEqual(result[0],'arrived')
        folded=[0j,1,12j,17+15j,120j]
        self.assertEqual(align_start(folded,1),folded)

    def test_fine_strip_order_and_completeness(self):
        c=Corridor(Path([0,100],21),100)
        c.token=5
        s=SimpleNamespace(seq=11,t=1,epoch='3',z=.42)
        layers=[]
        for tag,offset in [(2,0),(-3,2),(-30003,1),(-60003,3)]:
            layers.append(f'{tag} .94 '+''.join(f'{k*4+offset} 0 ' for k in range(9)))
        self.assertFalse(c.accept(s,'3 7 5 '+''.join(layers[:3])+'11 5'))
        self.assertTrue(c.accept(s,'3 7 5 '+''.join(layers)+'11 5'))
        self.assertEqual([z for z,_ in c.rows[2].ground],list(range(36)))

    def test_steep_forward_survey_cannot_enable_reverse(self):
        c=Corridor(Path([0,120],22),120)
        c.token=4
        c.refine=c.parking=True
        requests=[]
        c.sensor=SimpleNamespace(request=requests.append)
        for seq in (1,7):
            s=SimpleNamespace(seq=seq,epoch='2',t=seq/30,planar=0.,fz=.19)
            c.ask(s,0)
        tags=requests[-1][3:-1:5]
        self.assertEqual(len(tags),16)
        self.assertEqual([t for t in tags if t>=0],[2,5])
        self.assertFalse(c.reverse_support(s,0))

    def test_parked_edge_resolution(self):
        c=Corridor(Path([0,120],22),120)
        c.token=14
        c.refine=c.parking=True
        requests=[]
        c.sensor=SimpleNamespace(request=requests.append)
        for seq,n in ((1,36),(7,72),(13,36)):
            s=SimpleNamespace(seq=seq,epoch='1',t=seq/30,x=0,y=0,z=.42,
                              planar=0.,fx=1,fy=0,fz=0)
            c.ask(s,0)
            values=requests[-1]
            self.assertLessEqual(len(values),84)
            response=values[:3]
            for j in range(3,len(values)-1,5):
                tag,x,y,fx,fy=values[j:j+5]
                response.extend((tag,s.t))
                for k in range(-4,5):
                    response.extend((round(1.6*k+y,1),0))
                if n==72 and tag==-90003:
                    raw=' '.join(map(str,response+[s.seq,c.token]))
                    self.assertFalse(c.accept(s,raw))
            response.extend((s.seq,c.token))
            self.assertTrue(c.accept(s,' '.join(map(str,response))))
            for j in (2,5):
                cells=c.rows[j].ground
                self.assertEqual([z for z,_ in cells],[round(-6.4+14.4*k/n,1) for k in range(n)])
            self.assertEqual(c.rear[1].stamp,(1 if n==72 else seq)/30)
        self.assertFalse(c.reverse_support(SimpleNamespace(t=1.,x=0,y=0,fx=1,fy=0,z=.42),0))

    def test_lane_snap(self):
        for offset in (-9,5,10):
            pin=160+offset*1j
            r=Path([0,80,80+offset*1j,pin],22)
            self.assertEqual(r.goal,pin)
            self.assertLess(max(map(abs,r.k)),.04)
            self.assertLess(r.end,165)
        r=Path([0,80,80+35j,160+35j],22)
        self.assertGreater(r.end,190)

    def test_raised_median_is_not_a_lane(self):
        for sign in (-1,1):
            row=Row(5,1,[(.2 if sign*k>=2 else 0,0) for k in range(-4,5)])
            lo,hi,z=row.bounds(.2,1.2,sign*4.6)
            self.assertEqual(z,0)
            self.assertLessEqual(max(sign*lo,sign*hi),1.6)

    def test_sparse_terminal_guide(self):
        with self.assertRaises(ValueError):
            Path([0,35,310],21)
        r=Path([0,35,310],21,rolling=True)
        self.assertEqual(r.end,310)
        for p in ([0,35,35+260j],[0,35,-260],[0,35,650]):
            with self.assertRaises(ValueError):
                Path(p,21,rolling=True)

    def test_sparse_start(self):
        for f in (1,-1,1j,-1j):
            with self.assertRaises(ValueError):
                Path([0,240*f,280*f],22,initial_heading=f)
            self.assertEqual(Path([0,240*f,280*f],22,rolling=True,initial_heading=f).end,280)
            for h,z in ((-f,40*f),(f,40*f*1j),(0,40*f),(f,9*f),(f,-40*f)):
                with self.assertRaises(ValueError):
                    Path([0,240*f,240*f+z],22,rolling=True,initial_heading=h)

    def test_seam_needs_independent_clearance(self):
        c=Corridor(Path([0,80],20),80)
        w=c.world
        w.forward=1
        w.origin=0
        w.altitude=.42
        w.pitch=0
        s=SimpleNamespace(t=5)
        scan=[1]+[100]*24
        hit=20,4,.065
        self.assertFalse(c.clear_seam(s,hit,scan))
        c.rows[20]=Row(20,5,[(0,0)]*9)
        self.assertTrue(c.clear_seam(s,hit,scan))
        self.assertFalse(c.clear_seam(s,(20,4,.3),scan))
        scan[6]=19
        self.assertFalse(c.clear_seam(s,hit,scan))

    def test_distant_level_ground_band_is_rechecked_at_rest(self):
        for veto in ('','post','confirmed','stale','obscured','moving','old','same'):
            c=Corridor(Path([0,80],20),80)
            w=c.world
            w.forward=1
            w.strips=[-999]*15
            for seq,t in enumerate((1,2,2.12),1):
                w.seq=seq
                w.stamp=t
                w.pitch=-.024 if seq==1 else 0.
                w.altitude=45*.024-.68 if seq==1 else .42
                w.origin=0 if seq==1 else 39-.148j
                s=SimpleNamespace(t=t,z=w.altitude,planar=.2 if veto=='moving' else 0.,
                                  x=w.origin.real,y=w.origin.imag)
                scan=[seq]+[100]*32
                if seq==1:
                    for j in (*range(3,10,3),*range(22,30)):
                        scan[j]=45
                    if veto=='post':
                        scan[3]=100
                else:
                    if seq==3 and veto=='obscured':
                        scan[23]=6
                    c.ready=2 if veto=='same' else seq
                    c.rows[45]=Row(45,1 if veto=='stale' else t,[(.3 if veto=='old' else 0,0)]*18)
                c.rays(s,39,scan)
                if seq==1 and veto=='confirmed':
                    c.confirmed.update(c.hits)
                if seq==2:
                    self.assertIn((90,1),c.hits)
            self.assertEqual((90,1) in c.hits,bool(veto),veto)

    def test_confirmed_downhill_strip_needs_two_clear_stopped_sweeps(self):
        for veto in ('', 'post', 'wall', 'missing', 'moving', 'old'):
            c=Corridor(Path([0,80],20),80)
            w=c.world
            w.forward=1
            w.strips=[-999]*15
            for seq,(origin,t) in enumerate(((0,1),(2,1.12),(14,2),(14,2.12)),1):
                w.origin=origin
                w.stamp=t
                w.seq=seq
                w.pitch=-.1 if seq<=2 else 0.
                w.altitude=(20-origin)*.1-.68 if seq<=2 else .42
                s=SimpleNamespace(t=t,z=w.altitude,planar=.25 if veto=='moving' else 0,
                                  x=origin,y=0)
                scan=[seq]+[100]*32
                if seq<=2:
                    for j in (*range(3,22,3),*range(22,30)):
                        scan[j]=20-origin
                    if seq==1 and veto=='post':
                        scan[6]=100
                else:
                    if seq==3 and veto=='wall':
                        scan[22]=6
                    if veto!='missing':
                        c.rows[20]=Row(20,1 if veto=='old' else t,[(0,0)]*18)
                c.rays(s,14,scan)
                if seq==3:
                    self.assertIn((40,0),c.confirmed)
            self.assertEqual((40,0) in c.hits,bool(veto),veto)
            self.assertTrue(c.confirmed)

    def test_moving_pass_continuity_only_on_reverified_original_path(self):
        from lattice import Curve,Option
        from traffic import Actor
        def trial(sign,*,range_m=75,limit=24,reason='range',same=True,
                  observed=True,speed=12,age=.1,heading=.05,bike=False,
                  police=False,station=40,lead=35):
            c=Corridor(Path([0,115,230],37),230)
            p=Planner(c,37)
            if bike:
                p.wide=.62
            s=SimpleNamespace(x=station,y=sign*.4,z=.42,planar=20,
                              fx=1,fy=sign*heading,t=2.)
            w=c.world
            w.observed={'car'} if observed else set()
            w.tracks={'car':Actor(station+lead,speed,1,.42,police,2.-age,.1)}
            old=Curve(30,0,0,sign*3.65,38,5)
            p.best=Option(old,78,25,10,'range',.1,12)
            straight=Option(Curve(station,s.y,0,0,14,5),69,22,0,'range',.1,12)
            flank=Option(old if same else Curve(station,s.y,0,sign*3.65,38,5),
                         range_m,limit,95,reason,.1,12)
            feasible=[straight,flank]
            p.moving_pass(s,station,feasible)
            self.assertFalse(p.waiting)
            self.assertEqual((flank.limit,flank.room),(limit,range_m))
            return feasible==[flank]
        for sign in (1,-1):
            self.assertTrue(trial(sign))
            for case in (dict(range_m=52),dict(limit=18),dict(reason='edge'),
                         dict(same=False),dict(observed=False),dict(speed=20),
                         dict(age=.2),dict(heading=-.04),dict(bike=True),
                         dict(police=True),dict(station=60),dict(lead=23)):
                with self.subTest(sign=sign,case=case):
                    self.assertFalse(trial(sign,**case))

    def test_follow_until_clear(self):
        from lattice import closing_limit
        from traffic import Actor
        s=SimpleNamespace(x=0,y=0,z=.42,t=3,fx=0,fy=1)
        for side in (-1,1):
            def cap(y,v=12,age=0):
                a=Actor(12j+side*y,1j*v,1j,0,False,3-age,.05)
                return closing_limit(s,[a],6,5,.27)
            self.assertLess(cap(2.5),12)
            self.assertLess(cap(2.5,12,.12),cap(2.5))
            self.assertGreater(cap(3.9),25)
            self.assertGreater(cap(2.5,22),cap(2.5))

    def test_terminal_lead_along_bend(self):
        from traffic import Actor
        road=Path([0j,30,100+12j],22)
        c=Corridor(road,road.end)
        planner=Planner(c,22)
        pose=SimpleNamespace(z=.42,planar=21)
        lead=Actor(road.p[65],8*road.f[65],road.f[65],.42,False,0.,.1)
        c.world.tracks={'lead':lead}
        self.assertTrue(planner.finish_behind(pose,0,0))
        self.assertTrue(planner.finish_behind(pose,0,1.75))
        lead.height=6
        self.assertFalse(planner.finish_behind(pose,0,0))
        lead.height=.42
        lead.pos+=4j*road.f[65]
        self.assertFalse(planner.finish_behind(pose,0,0))
        lead.pos=road.p[65]

    def test_terminal_return_brakes_before_verified_gap(self):
        from lattice import Curve,Option
        from traffic import Actor
        c=Corridor(Path([0,150],24),150)
        planner=Planner(c,24)
        s=SimpleNamespace(x=110,y=3.65,z=.42,planar=15,fx=1,fy=0,t=1.)
        c.world.tracks={'lead':Actor(121,6,1,.42,False,1.,.1)}
        c.world.stamp=s.t
        c.world.observed={'lead'}
        for j in range(112,151,2):
            c.rows[j]=Row(j,s.t,[(0,0)]*9)
        planner.waiting={'lead':100}
        planner.best=Option(Curve(90,3.65,0.,3.65,10.,0.),40,24,0.,'goal',0.,12.)
        option=planner.plan(s,110,3.65,0.,0.)
        self.assertIn('lead',planner.waiting)
        self.assertEqual(option.curve.goal,3.65)
        self.assertGreater(option.limit,0)
        self.assertLessEqual(option.limit,speed_limit(16))

    def test_no_merge_in_front_of_lead_at_stop(self):
        for x in (24,35,50):
            result,_,_,margin,_=simulate([(x,10)])
            self.assertEqual(result,'arrived')
            self.assertGreater(margin,.35)

    def test_flank_confirmation_requires_repeated_scans_and_return(self):
        from traffic import Actor
        for sign in (1,-1):
            c=Corridor(Path([0,150],24),150)
            planner=Planner(c,24)
            w=c.world
            s=SimpleNamespace(x=35,y=sign*3.65,z=.42,planar=9,fx=1,fy=0)
            planner.waiting={'lost':10}
            planner.reservations={'lost':Actor(30,5,1,0,False,0,.1)}
            def observe(seq,clear):
                s.seq=seq
                s.t=seq/32
                gap=('1 0' if sign==1 else '0 1') if clear else '0 0'
                w.refresh(s,f'{seq} {s.t} 35 {s.y} .42 1 0 0 '+('0 '*15)+'gap '+gap)
                for j in range(37,120,3):
                    c.rows[j]=Row(j,s.t,[(0,0)]*9)
                return planner.plan(s,35,s.y,0,0)
            for seq in (4,8,16,20):
                observe(seq,True)
                self.assertTrue(planner.waiting)
            observe(24,False)
            c.transient=[(51,2)]
            for seq in (28,32,36):
                observe(seq,True)
                self.assertTrue(planner.waiting)
            c.transient=[]
            result=observe(40,True)
            self.assertFalse(planner.waiting)
            self.assertFalse(planner.passed)
            self.assertEqual(planner.cleared,{'lost'})
            self.assertEqual(result.curve.goal,0)

    def test_rolling_terminal_cross_link(self):
        for side in (-1,1):
            pin=263+side*13j
            road=Path([0,45,263,263,pin],24,rolling=True)
            self.assertEqual(road.goal,pin)
            self.assertLess(abs(road.p[-1]-pin),2)
            self.assertLess(max(map(abs,road.k)),.04)
            self.assertEqual(road.end,263)
            self.assertEqual(simulate(road=road)[0],'arrived')
            with self.assertRaises(ValueError):
                Path([0,45,263,263+side*25j],24,rolling=True)

    def test_stopped_oscillation_release_without_budget_reset(self):
        planner=Planner(Corridor(Path([0,120],24),120),24)
        planner.failed=[20]
        planner.retries=2
        def observe(t,y,room=35,speed=0):
            planner.commit(SimpleNamespace(t=t,planar=speed),20,
                           SimpleNamespace(curve=SimpleNamespace(goal=y),room=room,limit=8))
        for j in range(9):
            observe(.1*j,1.6*(-1)**j,speed=6)
        self.assertGreater(len(planner.swaps),3)
        for j in range(10):
            observe(1+.1*j,1.6,room=2)
        for j in range(5):
            observe(2+.1*j,1.6)
        observe(3,1.6)
        self.assertGreater(len(planner.swaps),3)
        for j in range(1,7):
            observe(3+.1*j,1.6)
        self.assertFalse(planner.swaps)
        self.assertEqual(planner.retries,2)
        self.assertEqual(planner.failed,[20])

    def test_bevelled_island_retains_both_lanes(self):
        for sign in (-1,1):
            cells=[]
            for k in range(36):
                x=.4*k-6.4
                cells.append((.21,0) if abs(x)<1.3 else
                             (.1,-.23 if x>0 else .23) if abs(x)<1.9 else (0,0))
            row=Row(12,1,cells)
            lanes=row.intervals(.2,.9,sign*3.5)
            self.assertEqual(len(lanes),2)
            self.assertTrue(all(lo*hi>0 and h==0 for lo,hi,h in lanes))
            self.assertTrue(lanes[0][0]*sign>0)
            c=Corridor(Path([0,120],21),120)
            s=SimpleNamespace(x=0,y=0,z=.42,planar=5,t=1,fx=1,fy=0)
            for j in range(2,87,3):
                c.rows[j]=Row(j,1,cells if j>30 else [(0,0)]*9)
            c.transient=[(44-4j*sign,1.1)]
            choice=Planner(c,21).plan(s,0,0,0,0)
            self.assertGreater(choice.curve.goal*sign,3)
            self.assertGreater(choice.room,65)

    def test_reverse_requires_fresh_rear_support_and_exit(self):
        from lattice import reverse_pose
        from pilot import Pilot
        from math import sin,cos
        driver=Pilot(Path([0,100],20),100,20)
        s=SimpleNamespace(x=20,y=0,fx=1,fy=0,t=1,z=.42,fz=0,planar=0)
        c=driver.c
        driver.i=20
        driver.why='bend'
        scan=[1]+[100]*24
        self.assertFalse(driver.can_back(s,20,1,scan))
        c.rear_pose=(20,1)
        c.rear={d:Row(d,1,[(0,0)]*18) for d in (1,3,5)}
        for k in (-.09,0,.09):
            self.assertTrue(c.reverse_support(s,k))
            q,g=reverse_pose(20,1,2.5,k)
            self.assertAlmostEqual(abs(g),1)
            self.assertAlmostEqual(g.imag,sin(-2.5*k))
            self.assertLess(abs(q-17.5),.3)
        self.assertFalse(driver.can_back(s,20,1,scan))
        for j in range(22,68,3):
            c.rows[j]=Row(j,1,[(0,0)]*9)
        c.rear[3].ground[8]=(-999,0)
        self.assertFalse(driver.can_back(s,20,1,scan))
        c.rear[3].ground[8]=(0,0)
        self.assertTrue(driver.can_back(s,20,1,scan))
        self.assertFalse(driver.can_back(s,20,1,scan[:-1]+[5]))
        s.t=1.55
        self.assertFalse(c.reverse_support(s,0))

    def test_convex_break_and_steady_downhill(self):
        c=Corridor(Path([0,150],26),150)
        def terrain(height):
            return [(j,[(-5,5,height(j))],.1) for j in range(2,86,4)]
        for grade in (-.15,0,.15):
            c.grades(0,terrain(lambda j:grade*j))
            self.assertFalse(c.crests)
        c.grades(0,terrain(lambda j:.14*max(0,j-50)))
        self.assertFalse(c.crests)
        c.grades(0,terrain(lambda j:-.14*max(0,j-50)))
        self.assertLess(c.crests[50],13)
        c.grades(50,[])
        self.assertIn(50,c.crests)
        c.grades(64,[])
        self.assertFalse(c.crests)

    def test_hairpin_requires_two_distinct_legs_and_surface(self):
        for sign in (-1,1):
            points=[0,80,80+6j*sign,15+6j*sign]
            r=Path(points,24,rolling=True)
            self.assertLess(max(map(abs,r.k)),.105)
            self.assertEqual(simulate(road=r)[0],'arrived')
            out=simulate(road=r,edge=lambda j,k:j<66 or j>98,seconds=12)
            self.assertNotEqual(out[0],'arrived')
            self.assertLess(out[2].real,68)
        with self.assertRaises(ValueError):
            Path([0,90,10],24,rolling=True)

    def test_arrival_interval_is_not_a_fixed_lane(self):
        r=Path([0,80],22)
        p=Planner(Corridor(r,80),22)
        for sign in (1,-1):
            lo,hi=sorted((sign*-.4,sign*2.8))
            bands=[(80,[(lo,hi,0)],.1)]
            self.assertAlmostEqual(p.stopping_offsets(bands,1.25)[0],sign*1.2)
            r.goal=80-3.7j*sign
            self.assertFalse(p.stopping_offsets(bands,1.25))
            r.goal=80
        self.assertFalse(p.stopping_offsets([(80,[(3.2,7.6,0)],.1)],1.25))

    def test_opposite_lane_needs_turning_space(self):
        for sign in (1,-1):
            p=[0,-12+10j*sign,-64+10j*sign,-110+10j*sign]
            r=Path(p,24,rolling=True,initial_heading=1)
            self.assertGreater(r.f[0].real,.98)
            self.assertEqual(r.goal,p[-1])
            self.assertEqual(simulate(road=r,pose=(0,1))[0],'arrived')
            blocked=simulate(road=r,pose=(0,1),edge=lambda j,k:j<9,seconds=6)
            self.assertLess(blocked[2].real,7)
            self.assertNotEqual(blocked[0],'arrived')
