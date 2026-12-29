"""Disarmed vehicle and observer around an off-centre stop at a narrowing kerb."""
from copy import deepcopy
from pathlib import Path
import test_pin
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from network import reference
from physics import Vehicle
from pilot import Pilot
from scenarios import start
from sensors import Sensor,Body
from style import Profile
from traffic import Actor


def setup(side=-1,mode=37,bike=False,width=4.85,taper=.23):
    road=reference([(0j,0,1),(240+0j,0,1)],240,mode)
    road.opposing={}
    first=start(complex(40.32,side*2.65),0,1+0j,240,0,bike)

    def ground(q,z):
        return .2 if side*q.imag>max(3.35,width-taper*(q.real-40)) else 0.

    def strip(q,f,z):
        return [(ground(q+1.6j*k*f,z),0.) for k in range(-4,5)]

    behind=Body(1,complex(25.4,first.y),1,.42)
    sensor=Sensor(SimpleNamespace(ground=ground,strip=strip),[behind])
    profile=Profile.parse(str(mode),str(int(bike)),'hoon' if mode==37 and not bike else '0','1')
    p=profile.apply(Pilot(road,road.end,mode,None))
    p.i=40
    p.c.sensor=sensor
    return p,sensor,Vehicle(first,bike)


class PinchedExit(TestCase):
    def test_mirrored_exit_with_delayed_simulated_actuation(self):
        for side,dt,width,taper in ((-1,.04,4.85,.23),(1,.05,4.85,.23),(-1,.03,5.,.25)):
            with self.subTest(side=side,dt=dt):
                p,sensor,car=setup(side,width=width,taper=taper)
                first=s=car.state
                phases=set()
                measured=False
                while s.t<8 and s.x<60:
                    scan=sensor.observe(s)
                    cmd=p(s,first,scan)
                    label=cmd[-1].split(',')[0]
                    phases.add(label)
                    if sensor.pending:
                        req=sensor.pending
                        self.assertLessEqual(len(req),84)
                        tags=[k for k in req[3:-1:5] if k>=0]
                        if tags==[38,39,40,41,43]:
                            measured=True
                            self.assertEqual(len(req),79)
                    if label=='back':
                        self.assertTrue(measured)
                        self.assertTrue(p.c.reverse_support(s,p.reverse_k))
                        self.assertGreater(p.reverse_k*side,0)
                        self.assertGreater(p.escape.room,8.5)
                        self.assertLess(abs(p.escape.curve.goal),abs(s.y))
                    if label=='reverse':
                        self.assertGreaterEqual(min(scan[-3:]),10)
                    s=car.step(cmd[:4],dt)
                    pos=complex(s.x,s.y)
                    f=complex(s.fx,s.fy)
                    for x in (-2.5,0,2.5):
                        for y in (-1.04,1.04):
                            self.assertEqual(sensor.scene.ground(pos+f*complex(x,y),0),0.)
                self.assertTrue({'body','back','reverse','settle','replan','range'}<=phases)
                self.assertEqual(p.planner.retries,1)
                self.assertGreaterEqual(s.x,60)

    def test_cet_stationary_request_takes_five_frames(self):
        p,sensor,car=setup()
        first=s=car.state
        for _ in range(35):
            cmd=p(s,first,sensor.observe(s))
            req=sensor.pending
            if req and req[3]==38:
                break
            s=car.step(cmd[:4],.04)
        else:
            self.fail('no edge survey')
        text=(Path(__file__).resolve().parents[1]/'independent/observer.lua').read_text()
        sections=text[text.index('local batch,previous,centreline'):text.index('local function curtainGrade')]
        test_pin.CombatMarker().execute(sections+"""
epoch=1
Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
CName={new=function(g) return g end}
Game={GetSpatialQueriesSystem=function() return {SyncRaycastByCollisionGroup=function(_,a,b)
    if a.x==b.x and a.y==b.y then return true,{position={z=0},normal={x=0,y=0,z=1}} end
    return false
end} end}
local raw='"""+' '.join(map(str,req))+"""'
local answer
io.open=function() return {read=function() return raw end,close=function() end} end
function write(name,data) assert(name=='road');answer=data end
local request="""+str(req[1])+"""
for j=1,5 do
    seq,clock=request+j,(request+j)*.04
    sections({x=40.32,y=-2.65,z=.42},{})
    assert((answer~=nil)==(j==5))
end
local a={}
for value in answer:gmatch('%S+') do a[#a+1]=tonumber(value) end
assert(#a==305 and a[2]==request and a[304]==seq)
for k,tag in ipairs({38,39,-40,40,-41,-30041,-60041,41,-42,-30042,-60042,43,-44,-30044,-60044}) do
    assert(a[(k-1)*20+4]==tag)
end
""")

    def test_guarded_measurements_and_live_obstacles(self):
        p,sensor,car=setup()
        first=s=car.state
        for _ in range(50):
            scan=sensor.observe(s)
            with patch.object(p,'can_back',return_value=False):
                cmd=p(s,first,scan)
            if p.c.restart_offset(s,p.i) and p.c.reverse_support(s,-.09):
                trial=deepcopy(p)
                if trial.can_back(s,complex(s.x,s.y),1,scan):
                    break
            s=car.step(cmd[:4],.04)
        else:
            self.fail('no verified candidate')
        pos=complex(s.x,s.y)
        # The prior forward bands alone cannot prove any departure.
        original=deepcopy(p)
        for d in (-2,-1,0,1,3):
            del original.c.rows[p.i+d]
        for k in (0.,-.09,.09):
            self.assertTrue(original.c.reverse_support(s,k))
            self.assertIsNone(original.planner.successor(s,p.i,pos,1,2.5,k))
        for case in ('missing','stale','rear','ray','hole','wall','person','crossing',
                     'traffic','veto','deadline','interrupt'):
            with self.subTest(case=case):
                pilot=deepcopy(p)
                c=pilot.c
                rays=list(scan)
                if case=='missing': del c.rows[41]
                if case=='stale': c.rows[39].stamp=s.t-.53
                if case=='rear': c.rear[3].ground[8]=(-999.,0.)
                if case=='ray': rays[-1]=9.9
                if case=='hole': c.rows[42].ground[:]=[(-999.,0.)]*36
                if case=='wall': c.hits={y:(pos+5+y*1j,s.t,s.z) for y in range(-2,9)}
                if case=='person': c.world.tracks['p']=Actor(pos-4,0,1,s.z,False,s.t,0,pedestrian=True)
                if case=='crossing': c.world.tracks['p']=Actor(pos+5+2j,-1j,-1j,s.z,False,s.t,0,pedestrian=True)
                if case=='traffic': c.world.stamp=s.t-.2
                if case=='veto': pilot.planner.waiting['car']=40
                if case=='deadline': pilot.planner.retries=2
                if case=='interrupt': pilot.invalidate(s)
                self.assertFalse(pilot.can_back(s,pos,1,rays))
                self.assertIsNone(pilot.retreat)

    def test_no_exit_on_tighter_lip_or_expired_samples(self):
        for dt,width in ((.04,4.6),(.06,4.85)):
            p,sensor,car=setup(width=width)
            first=s=car.state
            while s.t<2.4:
                cmd=p(s,first,sensor.observe(s))
                self.assertEqual(cmd[:4],(0,0,0,1))
                s=car.step(cmd[:4],dt)
            self.assertEqual(p.planner.retries,0)

    def test_other_profiles_keep_their_ordinary_survey(self):
        for mode,bike in ((22,False),(29,False),(37,True)):
            p,sensor,car=setup(mode=mode,bike=bike)
            c=p.c
            c.pinched=p.i
            c.refine=c.parking=c.deep=True
            c.request_survey(car.state,p.i)
            self.assertFalse(c.restart_offset(car.state,p.i))
            self.assertEqual([k for k in sensor.pending[3:-1:5] if k>=0],[42,45])
