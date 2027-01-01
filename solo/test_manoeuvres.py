"""Response learning, turn-out and transverse obstacle regression cases."""
from types import SimpleNamespace
from dataclasses import replace
from pathlib import Path
from unittest import TestCase
import math
import test_pin
from test_powerslide import course
from manoeuvres import Response, recovery, kerb_speed
from powerslide import HAIRPIN, QUARTER, Sequence, fit_turn


class ManoeuvreTests(TestCase):
    def test_braking_only_tightens_and_expires(self):
        _,s=course()
        r=Response()
        for k in range(8):
            r.observe(replace(s,seq=k,t=k*.04,vx=17-5*k*.04,gas=0,brake=.98),0,0,0)
        self.assertAlmostEqual(r.brake_cap,5.)
        r.observe(replace(s,t=.32,seq=8,assist=5),0,0,0)
        self.assertIsNone(r.brake_cap)

    def test_local_steering_identification(self):
        _,s=course()
        for key in (dict(seq=28),dict(assist=5),dict(car='new'),dict(air=1)):
            r=Response()
            for k in range(26):
                r.observe(replace(s,t=k*.04,seq=k,vx=16,gear=2,brake=0,centered=0),.25,.01,-.60)
            self.assertLess(r.steering(16,.15),.15)
            self.assertGreaterEqual(r.steering(16,.15),.132)
            self.assertEqual(r.steering(28,.15),.15)
            r.observe(replace(replace(s,t=1.04,seq=26),**key),.25,.01,-.60)
            self.assertFalse(r.samples)

    def test_shift_and_exit(self):
        r=Response()
        baseline=r.shift(18,3.,0,7)
        r.load=2
        self.assertGreater(r.shift(18,3.,.02,7),baseline)
        r.heave=1.
        self.assertIsNone(r.shift(18,3.,0,7))
        self.assertLess(kerb_speed(r.heave),kerb_speed(0))
        self.assertLess(r.exit_power(1,0,0),1)
        r.heave=0
        for side in [-1,1]:
            self.assertLess(r.exit_power(1,.16*side,.5*side),1)
            self.assertEqual(r.exit_power(-.5,.16*side,.5*side),-.5)
            self.assertGreater(side*recovery(-.5*side,.26*side,.6*side),0)

    def test_filtered_release_and_dead_zone(self):
        _,s=course()
        for side in [-1,1]:
            q=Sequence(HAIRPIN,s,side)
            for k in range(36):
                a=side*(.04*k+(.05 if k==35 else 0))
                f=complex(math.cos(a),math.sin(a))
                q.step(replace(s,t=s.t+.04*k,fx=f.real,fy=f.imag,vx=f.real*13,vy=f.imag*13),0)
            self.assertGreater(q.yaw,2)
            self.assertEqual(q.state,'sustain')
            q.state='recover'
            q.arc=q.target+.14
            q.rate=0
            cmd=q.step(replace(q.last,t=q.last.t+.04),0)
            self.assertGreater(side*cmd[0],.36)
            self.assertFalse(cmd[3])
            self.assertIsNone(q.done)

    def test_target_is_exit_tangent(self):
        for side in [-1,1]:
            p,s=course(side)
            t=fit_turn(QUARTER,14,side*1.48)
            self.assertAlmostEqual(Sequence(t,s,side).target,1.48)
            self.assertLess(t.duration,QUARTER.duration)

    def test_post_between_samples(self):
        observer=(Path(__file__).parents[1]/'independent/observer.lua').read_text()
        fn=observer[observer.index('local function crossCheck'):observer.index('local function sections')]
        test_pin.CombatMarker().execute(fn+"""
        Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
        for _,sign in ipairs({-1,1}) do
            local row={}
            for i=1,20 do row[i]=0 end
            local sq={SyncRaycastByCollisionGroup=function(self,a,b)
                return a.z>1,{position={x=0,y=sign*3.4}}
            end}
            crossCheck(sq,1,row,0,0,1,0)
            assert(row[11]==0 and row[11+sign*4]==-997 and row[11+sign*6]==-997)
        end
        """)


class TurnBeforeMerge(TestCase):
    @staticmethod
    def junction(side):
        from test_route_retry import street,pose,Network
        def arc(r):
            return [complex(r*math.sin(t/10*math.pi/2),side*22*(1-math.cos(t/10*math.pi/2)))
                    for t in range(11)]
        lines=[street(1,[-100,0],outgoing=[2,3]),
               street(2,arc(22),incoming=[1],outgoing=[4],flags=689),
               street(3,arc(17),incoming=[1],outgoing=[5],flags=49)]
        for i,r in ((4,22),(5,17)):
            lane=street(i,[complex(r,side*22),complex(r,side*190)],
                        incoming=[i-2],outgoing=[6] if i==4 else [])
            lane['group']=7
            lines.append(lane)
        lines.append(street(6,[complex(22,side*190),complex(22,side*300)],incoming=[4]))
        net=Network(lines)
        net.add_changes()
        return net,pose(-90+0j,1+0j,complex(22,side*280))

    def test_parallel_exit_keeps_pin_and_delays_shift(self):
        from routes import select
        for side in (-1,1):
            net,s=self.junction(side)
            road,plan=select(net,s,37)
            parts=plan['parts']
            self.assertEqual([lane for lane,_,_ in parts],[1,3,5,4,6])
            self.assertGreaterEqual(parts[2][2],38)
            self.assertIn((5,parts[2][2],4,parts[3][1]),net.shifts)
            self.assertAlmostEqual(abs(road.goal-complex(s.gx,s.gy)),0)
            self.assertEqual(plan['pin'],[s.gx,s.gy,s.gz])

    def test_no_transfer_or_existing_constraint(self):
        from routes import select
        for mode,blocked in [(22,()),(29,()),(37,(3,)),(37,())]:
            net,s=self.junction(1)
            if mode==37 and not blocked:
                net.shifts.clear()
                net.next[5]=[]
            _,plan=select(net,s,mode,blocked)
            self.assertEqual([x[0] for x in plan['parts']],[1,2,4,6])


class ShortTangent(TestCase):
    @staticmethod
    def junction(side=1):
        from test_route_retry import street,pose,Network
        from routes import link_merges
        rows=[street(1,[-90,0],outgoing=[2]),
              street(2,[0,23,23.4+.46j*side],incoming=[1],outgoing=[3],flags=49),
              street(3,[23.7+.46j*side,110+.46j*side],incoming=[2],outgoing=[4]),
              street(4,[110+.46j*side,250+.46j*side],incoming=[3]),
              # A second strip at the join supplies the missing pavement
              # under the rotated corner. It grants no directed connection.
              street(5,[21+.46j*side,26+.46j*side])]
        net=Network(rows)
        link_merges(net)
        s=pose(-70,1,220+.46j*side)
        result=(SimpleNamespace(end=1800,goal=complex(s.gx,s.gy)),
                dict(parts=[(4,0.,110.)],miss=0.,access=False,stop_bound=None,kerb_bound=None))
        return net,s,result

    def test_tangent_recovery_is_local_and_requires_support(self):
        from alternates import connected_exit
        for side in (-1,1):
            net,s,result=self.junction(side)
            self.assertFalse(net.next[2])
            road,plan=connected_exit(net,s,result)
            self.assertEqual(road.goal,result[0].goal)
            self.assertEqual(plan['parts'][-1],result[1]['parts'][-1])
            self.assertFalse(net.next[2])
            self.assertFalse(net.prev[3])
            net.lanes[5].z=[13.,13.]
            self.assertIsNone(connected_exit(net,s,result))

    def test_no_inferred_links_or_unsafe_crossings(self):
        from alternates import connected_exit
        for case in ('sharp','unlinked','reverse','deck','corner','moving','terminal'):
            net,s,result=self.junction()
            if case=='sharp':net.lanes[2].exits[0][2]=1
            if case=='unlinked':net.lanes[2].exits.clear()
            if case=='reverse':net.lanes[3].incoming.clear()
            if case=='deck':net.lanes[3].z[0]+=2
            if case=='corner':net.lanes[3].p[-1]+=60j
            if case=='moving':s.planar=5
            if case=='terminal':result[1]['parts'][-1]=(4,0.,87.)
            self.assertIsNone(connected_exit(net,s,result),case)
