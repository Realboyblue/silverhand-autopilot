# SPDX-License-Identifier: MIT
"""Disarmed observation and command checks. No live inputs."""
import math
import os
import unittest
from dataclasses import replace
from drive import State
from performance import Performance
from perf_events import Hazard, SuddenObstacle, WideCorner


def start():
    return State(1,'lease','hoon',0,.033,0,0,62,0,0,0,1,0,0,100,0,0,1,1,0,1800,0,0,0)


def frame(s,t,v=5,yaw=0,tail=0):
    return replace(s,t=t,seq=1+round(100*t),fx=math.cos(yaw),fy=math.sin(yaw),
                   vx=v*math.cos(yaw-tail),vy=v*math.sin(yaw-tail))


class PerformanceTest(unittest.TestCase):
    def test_no_propulsion_on_veto(self):
        a=start()
        for field,value in (('epoch','new'),('car','bike'),('fx',0),('x',math.nan),
                            ('t',.25),('hp',99),('air',1),('z',0)):
            pilot=Performance('eight',a)
            self.assertEqual(pilot.step(replace(a,**{field:value}))[1],0)
            self.assertTrue(pilot.failure)
            self.assertEqual(pilot.step(replace(a,t=.21))[1],0)

    def test_rotation_feedback_in_both_directions(self):
        s=start()
        for d in (-1,1):
            p=Performance('doughnut',s,side=d)
            self.assertEqual(p.step(s)[:4],(0,1,0,0))
            self.assertEqual(p.step(frame(s,.08))[:4],(-d,0,0,0))
            self.assertEqual(p.step(frame(s,.16,yaw=d*.1))[:4],(-d,0,0,1))
            self.assertEqual(p.step(frame(s,.23,yaw=d*.14))[:4],(-d,0,0,1))
            steer,gas,brake,hand,_=p.step(frame(s,.35,yaw=d*.32))
            self.assertGreater(gas,0)
            self.assertLess(steer*d,0)
            self.assertFalse(brake or hand)
            p.step(frame(s,.45,yaw=d*.48,tail=d*.45))
            self.assertAlmostEqual(p.slip,d*.45)

    def test_elapsed_time_cannot_complete_an_exercise(self):
        for k in Performance.kinds:
            a=start()
            pilot=Performance(k,a)
            for i in range(1,600):
                command=pilot.step(replace(a,t=i*.1,seq=i+1))
                turn,rt,lt,h,phase=command
                self.assertLessEqual(abs(turn),1)
                self.assertTrue(0<=rt<=1 and 0<=lt<=1 and h in (0,1))
                self.assertFalse(rt*lt or h*(rt+lt))
                if pilot.done:break
            self.assertTrue(pilot.done,k)
            self.assertTrue(pilot.failure,k)

    def test_slide_recovery_and_stop(self):
        s=start()
        p=Performance('recover',s)
        x=p.step(frame(s,.03,8,.05,.45))
        self.assertGreater(x[0],0)
        self.assertEqual(x[1],0)
        self.assertFalse(p.done)
        self.assertEqual(p.step(replace(s,t=.06,hp=97))[3],1)
        for t in (.20,.36,.51):
            p.step(replace(s,t=t))
            self.assertFalse(p.done)
        p.step(replace(s,t=.64))
        self.assertTrue(p.done)
        self.assertEqual(p.step(replace(s,t=.68))[:4],(0,0,0,0))

    def test_single_bounded_recovery_per_lobe(self):
        for d in (-1,1):
            p=Performance('eight',start(),side=d)
            p.phase='slide'
            p.turn,p.yaw,p.slip=2.6*d,1.05*d,.41*d
            s=frame(start(),.12,8.)
            self.assertEqual(p._track(s),(-d,0.,0.,1,'slide'))
            p.turn+=.45*d
            self.assertEqual(p._track(replace(s,t=.34))[3],0)
            self.assertEqual(p._track(replace(s,t=.42))[3],0)
            self.assertEqual(p.lobe,0)
            self.assertFalse(p.done)
            p.lobe=1
            p._begin()
            p.phase='slide'
            p.yaw,p.slip=-d,-.41*d
            self.assertEqual(p._track(s),(d,0.,0.,1,'slide'))
            self.assertEqual(p._track(replace(s,t=.62))[3],0)

    def test_lobe_boundaries_and_fast_grip_stop(self):
        for rate,slip,v,heading in ((1.4,.33,8,2),(.9,.7,8,2),(.8,.2,4,2),(.8,.4,7,4)):
            p=Performance('eight',start())
            p.phase='slide'
            p.turn,p.yaw,p.slip=heading,rate,slip
            self.assertEqual(p._track(frame(start(),.1,v))[3],0)
        p=Performance('eight',start())
        p.phase='slide'
        p.turn,p.yaw,p.slip=2.5,1.,.32
        self.assertEqual(p._track(frame(start(),.12,8.))[3],1)
        p.slip=.15
        self.assertGreater(p._track(frame(start(),.17,10.8))[2],0)
        self.assertEqual(p.failure,'eight regained grip at speed')

    def test_only_carry_partial_power_during_shallow_intersection_catch(self):
        s=frame(start(),.12,8.)
        for kind,slip,expected in (('intersection',.23,.55),('intersection',.35,0.),('flick',.23,0.)):
            for d in (-1,1):
                p=Performance(kind,start(),side=d)
                p.phase='slide'
                p.exit_heading=d*math.pi/2
                p.turn,p.yaw,p.slip=d*1.2,d*1.65,d*slip
                steer,gas,brake,hand,phase=p._exit(s)
                self.assertGreater(d*steer,0)
                self.assertEqual((gas,brake,hand,phase),(expected,0,0,'recover'))
                p.slip=d*.55
                self.assertEqual(p._exit(s)[1],0)
                p.slip=d*.22
                self.assertEqual(p._exit(s)[1],0)

    def test_catch_taper_and_safety_limits(self):
        s=frame(start(),.12,8.)
        for d in (-1,1):
            for slip,expected in ((.28,.5),(.315,.215),(.35,0.),(.45,0.),(-.1,0.)):
                p=Performance('intersection',start(),side=d)
                p.phase='slide'
                p.exit_heading=d*math.pi/2
                p.turn,p.yaw,p.slip=d*1.2,d*1.65,d*slip
                cmd=p._exit(s)
                self.assertAlmostEqual(cmd[1],expected)
                self.assertEqual(cmd[2:4],(0,0))
                p.slip=.53*d
                self.assertEqual(p._exit(s)[1],0.)
                p.slip=.21*d
                self.assertEqual(p._exit(s)[1],0.)
            for yaw in (.70,2.2):
                p=Performance('intersection',start(),side=d)
                p.phase='slide'
                p.exit_heading=d*math.pi/2
                p.turn,p.yaw,p.slip=1.55*d,yaw*d,.29*d
                self.assertEqual(p._exit(s)[1],0.)

    def test_reverse_before_pivot(self):
        s=start()
        p=Performance('j_turn',s)
        self.assertEqual(p.step(s)[:4],(0,0,1,0))
        self.assertEqual(p.step(frame(s,.1,-7))[:4],(1,0,1,0))

    def test_local_coordinates(self):
        a=replace(start(),x=120,y=90,fx=0,fy=1)
        p=Performance('slalom',a)
        p.step(replace(a,t=.02,x=118,y=101))
        self.assertAlmostEqual(p.position,11+2j)

    def test_bad_settings(self):
        for change in ({'side':0},{'count':6},{'lead':math.inf},{'radius':math.nan}):
            with self.assertRaises(ValueError):Performance('eight',start(),**change)


class EventTest(unittest.TestCase):
    def test_cue_controls_direction_and_veto_latches(self):
        s=start()
        for side in (-1,1):
            p=SuddenObstacle(s)
            a=frame(s,.04,14.)
            self.assertEqual(p.step(a,clear=True)[0],0)
            b=frame(s,.08,14.)
            cmd=p.step(b,cue=Hazard(b.seq,32.,side),clear=True)
            self.assertLess(cmd[0]*side,0)
            self.assertGreater(p.step(frame(s,.12,14.))[2],0)
            self.assertEqual(p.step(frame(s,.16,14.),clear=True)[1],0)
            self.assertEqual(p.failure,'path veto')

    def test_bad_cues_do_not_arm(self):
        s=start()
        a=frame(s,.04,14.)
        for bad in (Hazard(s.seq,32,1),Hazard(a.seq,32,0),Hazard(a.seq,10,1),
                    Hazard(a.seq,math.nan,1)):
            p=SuddenObstacle(s)
            steer,rt,lt,_,_=p.step(a,cue=bad,clear=True)
            self.assertEqual((steer,rt),(0,0))
            self.assertGreater(lt,0)
            self.assertTrue(p.failure)

    def test_missing_steering_response_does_not_confirm_understeer(self):
        s=start()
        p=WideCorner(s)
        for i in range(1,12):
            p.step(replace(frame(s,.04*i,17.),x=34+i*.68))
        self.assertFalse(p.triggered)


@unittest.skipUnless(os.environ.get('SVD_PERF_LIB') and os.environ.get('SVD_PERF_FIT'),
                     'optional disarmed fitted Street model')
class StreetEventTest(unittest.TestCase):
    """Set SVD_PERF_LIB and SVD_PERF_FIT to a trusted local plant and fit.json."""
    def test_flat_approach_disturbances(self):
        import json
        import sys
        from pathlib import Path
        old_path=list(sys.path)
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
        try:
            from performance_trials import run, Chassis
        finally:
            sys.path[:]=old_path
        lib=Path(os.environ['SVD_PERF_LIB'])
        fit=Chassis(**json.loads(Path(os.environ['SVD_PERF_FIT']).read_text()))
        # The hazard's location and side are private to the test harness
        # until the observation arrives. No motion or state is injected.
        class Approach(SuddenObstacle):
            def step(self,s):
                cue=None
                if self.hazard is None and s.x>=station-visibility:
                    cue=Hazard(s.seq,station-s.x,side)
                return super().step(s,cue=cue,clear=True)

        for dt,delay,side in ((.030,.06,1),(.033,.10,1),(.040,.07,-1)):
            def exercise(factory):
                return run(lib,fit,'avoid',dt=dt,delay=delay,side=side,controller=factory)
            for station,visibility in ((51,32),(74,40),(69,47)):
                with self.subTest(dt=dt,station=station):
                    a,reason=exercise(lambda kind,s,**kw:Approach(s))
                    self.assertIsNone(reason)
                    self.assertGreater(a[-1].x,station+40)
                    self.assertLess(abs(a[-1].y),1.)
                    self.assertGreater(min(side*x.y for x in a if abs(x.x-station)<4.),3.)
                    self.assertFalse(any(x.turn for x in a if x.x<station-visibility))
            with self.subTest(dt=dt,corner=True):
                a,reason=exercise(lambda kind,s,**kw:WideCorner(s,side=side))
                self.assertIsNone(reason)
                self.assertTrue(any(x.phase=='unload' for x in a))
                self.assertGreater(a[-1].y*side,27.)
                self.assertLess(abs(a[-1].x-52.),1.)
                self.assertLess(abs(a[-1].angle-side*math.pi/2),.15)


if __name__=='__main__':
    unittest.main()
