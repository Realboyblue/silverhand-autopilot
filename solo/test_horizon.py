"""Bounded numerical checks, no engine or trip."""
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from corridor import stopping
from lattice import Curve, nearby, objects
from network import reference
from pilot import Pilot
from scenarios import start
from sensors import Sensor, Body
from style import Profile


class Horizon(unittest.TestCase):
    def test_short_corner_restart_keeps_braking_and_unrestricted_exits(self):
        from pilot import corner_launch
        for side in (-1,1):
            h=.39*side
            self.assertEqual(corner_launch(.96,1,h,2.8,.67),.45)
            self.assertEqual(corner_launch(-1,1,h,2.8,.67),-1)
            for args in ((0,h,2.8,.67),(1,h,14,2),(1,.1,3,1),(1,h,3,11)):
                self.assertEqual(corner_launch(.96,*args),.96)

    def test_crossing_outside_camera_obeys_occlusion_and_gap_protocol(self):
        for side in (-1,1):
            cars=[Body(i,6+d*side*1j,-side*1j,.42,velocity=-10j*side)
                  for i,d in enumerate((14,10,27))]
            for mode in ('flank-before','flank'):
                s,p,sensor=self.create(29,False,cars,velocity=8)
                sensor.fault=mode
                s=replace(s,t=.033,seq=1)
                sensor.observe(s)
                p.c.world.refresh(s,sensor.world)
                self.assertEqual(p.c.world.observed,{'1'} if mode=='flank' else set())
                self.assertEqual(sensor.world.split()[-3:],['gap','1','1'])

    def test_crowded_fork_requires_fresh_stationary_queue_and_pedestrian(self):
        from traffic import Actor
        s,p,_=self.create(29,False,velocity=8)
        s=replace(s,t=1.)
        w=p.c.world
        p.c.road.junction=[25]*len(p.c.road.p)
        lead=Actor(20+0j,0j,1+0j,s.z,False,1.,0.,still_s=.5)
        for side in (-1,1):
            ped=replace(lead,pos=31+side*4.8j,pedestrian=True)
            w.tracks={'lead':lead,'ped':ped}
            w.observed=set(w.tracks)
            check=lambda: p.planner.crowded_fork(s,0)
            self.assertEqual(check(),(ped.pos,))
            w.observed={'lead'}
            self.assertFalse(check())
            w.observed=set(w.tracks)
            for actor in (replace(ped,stamp=.79),replace(ped,velocity=1j),
                          replace(ped,height=s.z+4)):
                w.tracks['ped']=actor
                self.assertFalse(check())
            w.tracks['ped']=ped
            w.tracks['lead']=replace(lead,velocity=5.)
            self.assertFalse(check())

    def test_keep_centre_stoppable_only_on_confirmed_pinch(self):
        s,p,_=self.create(29,False,velocity=14)
        s=replace(s,t=1.)
        a=SimpleNamespace(pedestrian=False,police=False,velocity=0.,height=s.z,
                          pos=22+0j,stamp=1.,heading=1+0j)
        p.c.world.tracks['lead']=a
        p.c.world.observed={'lead'}
        for side in (-1,1):
            for count,expected in [(0,False),(1,False),(2,True)]:
                lo,hi=sorted((-2*side,6*side))
                bands=[(22,[(lo,hi,0)],0)]
                bands.extend((j,[(-2,2,0)],0) for j in range(28,28+count))
                best=SimpleNamespace(reason='body',room=25,limit=15.,curve=SimpleNamespace(goal=0))
                p.planner.reserve_return(s,0,bands,best)
                self.assertEqual(best.limit<15.,expected)
                best.limit=0.
                p.planner.reserve_return(s,0,bands,best)
                self.assertEqual(best.limit,0.)

    def create(self,speed=37,bike=True,bodies=(),surveys=(),velocity=25):
        road=reference([(0j,0,1),(400+0j,0,1)],400,speed)
        pilot=Profile(speed,bike,False,False).apply(Pilot(road,road.end,speed))
        sensor=Sensor(SimpleNamespace(surveys=surveys,ground=lambda p,z:0.,
                        strip=lambda p,f,z:[(0.,0.)]*9),list(bodies))
        state=replace(start(0j,0,1+0j,400,0,bike),vx=velocity)
        c=pilot.c
        c.token=sensor.token
        c.sensor=sensor
        c.ask(state,0)
        return state,pilot,sensor

    def sample(self,**options):
        s,pilot,sensor=self.create(**options)
        c=pilot.c
        for seq in range(1,6):
            s=replace(s,seq=seq,t=seq/30)
            scan=sensor.observe(s)
        self.assertTrue(c.accept(s,sensor.road))
        c.world.refresh(s,sensor.world)
        c.rays(s,0,scan)
        return s,pilot,scan

    def check(self,s,pilot):
        c=pilot.c
        bands=c.sections(s,0,0,branches=True)
        bodies=nearby(c.road,0,bands[-1][0],list(objects(c,s)))
        return pilot.planner.assess(s,0,0,Curve(0,0,0,0,25,0),bands,bodies)

    def test_equal_short_footprints_and_cadence(self):
        normal=self.create(29)[2].pending
        long=self.create()[2].pending
        self.assertEqual(len(long),149)
        self.assertEqual(len(normal),79)
        self.assertEqual(normal[:-1],long[:len(normal)-1])
        self.assertEqual(long[len(normal)-1:-1:5],list(range(99,269,13)))
        for opts in (dict(speed=22),dict(speed=29),dict(velocity=17)):
            s,p,scan=self.sample(**opts)
            self.assertEqual(len(scan),33)
            self.assertEqual(p.c.sections(s,0,0)[-1][0],86)
            if not p.c.sprint:
                p.c.world.pitch=.08
                p.c.rows[89]=replace(p.c.rows[86],station=89)
                self.assertEqual(p.c.sections(s,0,0)[-1][0],89)
        s,p,_=self.create()
        p.c.road.k[50]=.05
        self.assertFalse(p.c.ahead(s,0))

    def test_settled_offset_has_its_own_sightline(self):
        for side in (-1,1):
            s,p,_=self.sample(bike=False)
            c=p.c
            y=side*1.6
            s=replace(s,y=y)
            c.world.origin=complex(0,y)
            bands=c.sections(s,0,y,branches=True)
            bodies=nearby(c.road,0,bands[-1][0],[])
            def limit(offset=y):
                curve=Curve(0,offset,0,y,35,0)
                return p.planner.assess(s,0,offset,curve,bands,bodies).limit
            self.assertGreater(limit(),37)
            self.assertLessEqual(limit(0.),37)
            p.planner.waiting[1]=1
            self.assertLessEqual(limit(),37)
            p.planner.waiting.clear()
            c.world.origin=-1j*y
            self.assertLess(limit(),30.)

    def test_power_through_a_supported_trim_requires_extra_width(self):
        for y in (1.95,-1.95,3.39,-3.39):
            s,p,_=self.sample(bike=False)
            c=p.c
            sign=1 if y>0 else -1
            goal,edge=(1.6,3.05) if abs(y)<2 else (3.01,4.65)
            s=replace(s,y=y,vx=35)
            c.world.origin=complex(0,y)
            bands=c.sections(s,0,y,branches=True)
            bodies=nearby(c.road,0,bands[-1][0],[])
            curve=Curve(0,y,0,sign*goal,48,0)
            def check(rows=bands,line=curve):
                return p.planner.assess(s,0,y,line,rows,bodies)
            self.assertGreater(check().limit,37)
            self.assertLessEqual(check(line=replace(curve,goal=sign*(goal-.3))).limit,37)
            c.road.junction[0]=60
            self.assertLessEqual(check().limit,37)
            c.road.junction[0]=float('inf')
            narrow=[(j,[(-edge,edge,0.)],age)for j,_,age in bands]
            self.assertLess(check(narrow).limit,37)
            c.world.origin=complex(0,-y)
            self.assertLess(check().limit,30)

    def test_speed_limited_by_evidence(self):
        for bike in (True,False):
            s,p,scan=self.sample(bike=bike)
            self.assertEqual(len(scan),35)
            self.assertEqual(scan[30:],[2000000001,300.,100.,100.,100.])
            result=self.check(s,p)
            self.assertGreater(result.limit,50.)
            self.assertLessEqual(stopping(result.limit)-result.room,1e-9)
            self.assertLess(self.check(replace(s,t=s.t+.16),p).limit,30)

    def test_car_pace_requires_live_open_road(self):
        for speed,expected in ((22,22),(29,34),(37,None)):
            s,p,scan=self.sample(speed=speed,bike=False)
            if expected is None:
                self.assertGreater(self.check(s,p).limit,50.)
            else:
                self.assertEqual(self.check(s,p).limit,expected)
            self.assertEqual(len(scan),33 if speed==22 else 35)
            p.c.axial_clear=False
            self.assertLessEqual(self.check(s,p).limit,speed)
            self.assertLess(self.check(s,p).limit,30.)

    def test_far_ground_gap_and_grade_veto(self):
        s,p,_=self.sample()
        p.c.rows[112].ground=[(-999,0)]*9
        self.assertLess(self.check(s,p).room,112)
        s,p,_=self.sample()
        p.road.deck[101]=1
        self.assertLess(self.check(s,p).room,101)

    def test_missing_or_wrong_extension_loses_credit(self):
        for old in (True,False):
            s,p,scan=self.sample()
            if old:
                scan=scan[:30]+scan[-3:]
            else:
                scan[30]+=1
            p.c.rays(s,0,scan)
            self.assertLess(self.check(s,p).limit,30)

    def test_measured_height_and_early_hits_limit_reach(self):
        s,p,scan=self.sample()
        p.c.rows[112].ground=[(.5,0)]*9
        self.assertLess(self.check(s,p).room,112)
        s,p,scan=self.sample()
        scan[31]=72.
        p.c.rays(s,0,scan)
        self.assertLess(self.check(s,p).room,72)
        s,p,scan=self.sample()
        scan[6]=53.
        p.c.rays(s,0,scan)
        self.assertLess(self.check(s,p).room,53)

    def test_far_actors_and_bumper_block(self):
        for kind in (0,1,2,3):
            s,p,scan=self.sample(bodies=[Body(1,108+0j,1,.42,kind=kind)])
            self.assertLess(scan[31],108)
            self.assertEqual('1' in p.c.world.observed,kind!=3)
            self.assertLess(self.check(s,p).room,108)
        tile=SimpleNamespace(cells=[(0.,0.,0.,108.,.6)])
        s,p,scan=self.sample(surveys=[tile])
        self.assertLess(scan[31],108)
        self.assertLess(self.check(s,p).room,108)

    def test_no_credit_past_old_curtain_without_new_tag(self):
        s,p,scan=self.sample(bike=False)
        scan[30:32]=[1000000001,200.]
        p.c.rays(s,0,scan)
        self.assertLessEqual(self.check(s,p).room,160)
        for kind in (0,1,2,3):
            s,p,scan=self.sample(bike=False,bodies=[Body(1,218+2.5j,1,.42,kind=kind)])
            self.assertLess(scan[31],218)
            self.assertLess(self.check(s,p).room,218)

    def test_only_full_send_pins_accelerator_to_live_limit(self):
        from pilot import pedal_request
        self.assertEqual(pedal_request(28,27,0,True,'range'),1.)
        self.assertLess(pedal_request(28,27,0,False,'range'),.5)
        self.assertLess(pedal_request(28,27,0,True,'body'),.5)
        self.assertEqual(pedal_request(20,27,0,True,'range'),-1.)

    def test_expired_interleaved_row_is_neither_evidence_nor_a_wall(self):
        s,p,scan=self.sample(bike=False)
        expected=self.check(s,p).room
        self.assertGreater(expected,245)
        # Full previous batch interleaved with the fresh 86, 99, 112 rows.
        p.c.rows[91]=replace(p.c.rows[86],station=91,stamp=s.t-.48)
        self.assertAlmostEqual(self.check(s,p).room,expected)
        # The old 91 row cannot span a hole in fresh measurements.
        del p.c.rows[99]
        self.assertLess(self.check(s,p).room,100)
