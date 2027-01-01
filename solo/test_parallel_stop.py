"""A stationary Full Send check must buy the real footprint before release."""
from dataclasses import replace
from pathlib import Path
from unittest import TestCase
from unittest.mock import Mock

from engine import Profile,Trip
from routes import select
from scenarios import start,Scene,Network
from sensors import Sensor
from terminal import STATIONS, evidence
from test_paired_departure import pair
import test_pin


class ParallelStop(TestCase):
    def setup_trip(self,side=1,mode=37,x=100.,height=.25):
        net=Network(pair(side))
        self.first=start(20+0j,7,1,100+5j*side,7)
        self.pose=replace(self.first,x=x,y=side*1.095,z=7.42+height)
        road,_=select(net,self.first,mode)
        self.assertEqual(road.stop_bound,1.25)
        # Directed height is a prior. The observed ground and rest pose
        # must agree independently, including a quarter-metre deck bias.
        rows=pair(side)
        for row in rows:
            for point in row['points']:
                point[2]+=height
        self.sensor=Sensor(Scene(Network(rows)),[])
        self.worker=Mock()
        profile=Profile.parse(str(mode),'0','hoon' if mode==37 else '0','1')
        self.trip=Trip(road,profile,None,net,self.worker,None,sensor=self.sensor)
        self.p=self.trip.driver
        self.p.i=road.end-3
        self.now=self.pose
        self.requests=[]
        self.held=None

    def step(self,dt=.04,*,empty=False,**changes):
        s=self.now=replace(self.pose,seq=self.now.seq+1,t=self.now.t+dt,dt=dt,**changes)
        scan=self.sensor.observe(s)
        if empty:
            self.p.c.terminal.clear()
        cmd=self.trip.tick(s,self.first,scan,s.t)
        if self.sensor.pending and self.p.parallel_check:
            self.requests.append(self.sensor.pending)
        if cmd[-1]=='checking-stop':
            if self.held is None:
                self.held=s
            self.assertEqual(cmd[:4],(0,0,0,1))
        return cmd

    def wait(self):
        for _ in range(22):
            cmd=self.step(empty=True)
            if cmd[-1]=='checking-stop':
                break
        self.assertIsNotNone(self.held)
        self.assertFalse(self.trip.pending)
        self.assertAlmostEqual(self.now.t,.6)
        self.assertFalse(self.p.c.terminal)
        proof=evidence(self.p.c,self.now,self.first,False)
        self.assertEqual(proof['rows'],0)
        self.assertTrue(proof['clear'])
        self.assertFalse(proof['same_deck'])

    def verify(self,dt=.04):
        while self.now.t-self.held.t<1.2:
            cmd=self.step(dt)
            if cmd[-1]=='check-park':
                break
            self.assertEqual(cmd[:4],(0,0,0,1))
            self.assertFalse(self.trip.pending)
        self.assertEqual(cmd,(0,0,0,0,'check-park'))
        self.assertTrue(evidence(self.p.c,self.now,self.first,False)['same_deck'])
        self.assertFalse(self.trip.completed)
        self.assertTrue(self.trip.park_ack(self.now))
        self.worker.submit.assert_not_called()

    def direct_stop(self):
        self.setup_trip(height=0.)
        self.first=replace(self.first,gy=0.)
        self.now=self.pose=replace(self.pose,x=98.65,y=0.)
        net=Network(pair())
        road,_=select(net,self.first,37)
        self.assertFalse(getattr(road,'stop_bound',None))
        self.trip=Trip(road,self.trip.profile,None,net,self.worker,None,sensor=self.sensor)
        self.p=self.trip.driver
        self.p.i=road.end-1
        for _ in range(24):
            cmd=self.step(empty=True)
            self.assertEqual(cmd[0:2],(0,0))
            self.assertNotIn(cmd[-1],('check-park','arrived'))
            if self.p.parallel_check:
                break
        self.assertIsNotNone(self.p.parallel_check)
        self.assertFalse(self.p.c.terminal)

    def test_direct_pin_with_no_evidence_times_out_under_brake(self):
        self.direct_stop()
        from unittest.mock import patch
        with patch('terminal.measured_support',return_value={}):
            with self.assertRaisesRegex(ValueError,'unverified terminal stop'):
                for _ in range(48):
                    cmd=self.step()
                    self.assertEqual(cmd[:4],(0,0,0,1))
        self.assertFalse(self.trip.completed)
        self.worker.submit.assert_not_called()

    def test_direct_pin_with_empty_rolling_scan_rechecks_before_neutral(self):
        self.direct_stop()
        for _ in range(28):
            cmd=self.step()
            if cmd[-1]=='check-park':
                break
            self.assertEqual(cmd[:4],(0,0,0,1))
        self.assertEqual(cmd[-1],'check-park')
        proof=evidence(self.p.c,self.now,self.first,False)
        self.assertTrue(proof['support'] and proof['clear'] and proof['aligned'])
        self.worker.submit.assert_not_called()

    def test_original_pin_mirrored_rests_and_neutral_ack(self):
        for side in (-1,1):
            self.setup_trip(side)
            self.wait()
            self.assertAlmostEqual(abs(complex(self.now.x,self.now.y)-self.p.road.goal),3.905)
            self.verify()
            self.assertEqual(self.p.road.goal,100+5j*side)
            self.assertLess(self.now.t-self.held.t,.55)
            for _ in range(18):
                cmd=self.step()
                self.assertEqual(cmd[:4],(0,0,0,0))
                self.assertFalse(self.trip.completed)
                self.assertTrue(self.trip.park_ack(self.now))
                if cmd[-1]=='arrived':
                    break
            self.assertTrue(self.trip.completed)
            self.assertGreaterEqual(self.now.t-self.trip.neutral_since,.65)

    def test_hitch_discards_evidence_and_rebuilds_rest_on_original_deadline(self):
        self.setup_trip(x=99.45)
        self.wait()
        original=self.p.c
        self.step(.11)
        self.assertIsNot(self.p.c,original)
        self.assertFalse(self.p.c.terminal)
        self.assertIs(self.p.parallel_check[0],self.held)
        self.verify()
        self.assertGreaterEqual(self.now.t-self.held.t,.66)
        self.assertLess(self.now.t-self.held.t,1.2)
        self.assertEqual(len(self.p.c.terminal),8)
        self.assertIn(-6,self.p.c.terminal)
        self.assertIn(1,self.p.c.terminal)
        self.assertTrue(all(row.stamp>self.held.t for row in self.p.c.terminal.values()))

    def test_missing_and_wrong_deck_never_promote_even_after_reset(self):
        for reason in ('missing','deck','median'):
            self.setup_trip()
            self.wait()
            source=self.sensor.scene.strip
            def damaged(q,f,height):
                rows=source(q,f,height)
                if reason=='missing':
                    return [(-999.,0.)]*9
                if reason=='deck':
                    return [(z-.25,m) for z,m in rows]
                return [(-997.,0.) if 2.8<q.imag+1.6*(k-4)<3.6 else row for k,row in enumerate(rows)]
            self.sensor.scene.strip=damaged
            for n in range(32):
                cmd=self.step(.11 if n==2 else .04)
                self.assertEqual(cmd[:4],(0,0,0,1),reason)
                self.assertFalse(self.trip.completed)
                if self.trip.pending:
                    break
                self.assertFalse(self.trip.park_pending)
            self.assertTrue(self.trip.pending,reason)
            self.assertEqual(cmd[-1],'planning')
            self.assertTrue(1.2<=self.now.t-self.held.t<1.25)
            self.assertEqual(self.trip.avoid,{self.p.road.ids[-1]})

    def test_stale_traffic_or_late_hitch_cannot_extend_deadline(self):
        for failure in ('stale','hitch'):
            self.setup_trip()
            self.wait()
            self.sensor.scene.strip=lambda *_:[(-999.,0.)]*9
            for _ in range(22):
                self.assertEqual(self.step()[:4],(0,0,0,1))
            if failure=='stale':
                frozen=self.sensor.scan
                self.sensor.observe=lambda s:frozen
            for n in range(10):
                cmd=self.step(.11 if failure=='hitch' and n==4 else .04)
                self.assertEqual(cmd[:4],(0,0,0,1))
                if cmd[-1]=='fail-stop':
                    break
            self.assertEqual(cmd[-1],'fail-stop')
            self.assertLess(self.now.t-self.held.t,1.25)
            self.assertFalse(self.trip.completed)
            self.worker.submit.assert_not_called()

    def test_hitch_during_handoff_requires_same_deck_again(self):
        self.setup_trip()
        self.wait()
        self.verify()
        self.sensor.scene.strip=lambda *_:[(-999.,0.)]*9
        for n in range(35):
            cmd=self.step(.12 if not n else .04)
            self.assertEqual(cmd[:4],(0,0,0,1))
            self.assertFalse(self.trip.completed)
        self.assertTrue(self.trip.hill_hold)

    def test_motion_and_unrelated_styles_do_not_reuse_stop(self):
        self.setup_trip()
        self.wait()
        self.assertEqual(self.step(x=100.1)[-1],'fail-stop')
        self.assertFalse(self.trip.completed)
        for mode in (22,29):
            self.setup_trip(mode=mode)
            for n in range(19):
                self.step(empty=True)
                if self.trip.pending:
                    break
            self.assertTrue(self.trip.pending)
            self.assertIsNone(self.p.parallel_check)

    def test_cet_scan_protocol_covers_both_ends_in_two_batches(self):
        self.setup_trip(x=99.45)
        self.wait()
        self.verify(dt=.08)
        self.assertLess(self.now.t-self.held.t,1.2)
        byseq={request[1]:request for request in self.requests if request[1]>self.held.seq}
        requests=list(byseq.values())[:2]
        self.assertEqual(len(requests),2)
        first,end=self.p.c.stop_scan
        wanted=set(STATIONS[first:end])
        self.assertEqual(wanted,set(range(-6,2)))
        self.assertTrue(all(len(req)<=84 for req in requests))
        # Feed the exact requests to the shipped CET observer. It has
        # only three rows per tick and may never wrap grades mid-batch.
        text=(Path(__file__).resolve().parents[1]/'independent/observer.lua').read_text()
        sections=text[text.index('local batch,previous,centreline'):text.index('local function curtainGrade')]
        lines=[]
        for req in requests:
            lines.append("sample('"+' '.join(map(str,req))+"',"+str(req[1])+","+str((len(req)-4)//5)+")")
        test_pin.CombatMarker().execute(sections+"""
epoch=1
Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
CName={new=function(g) return g end}
Game={GetSpatialQueriesSystem=function() return {SyncRaycastByCollisionGroup=function(_,a,b)
    if a.x==b.x and a.y==b.y then return true,{position={z=7.25},normal={x=0,y=0,z=1}} end
    return false
end} end}
local raw,result
local seen={}
io.open=function() return {read=function() return raw end,close=function() end} end
function write(name,data) assert(name=='road');result=data end
function sample(line,request,n)
    raw,result=line,nil
    for i=1,math.ceil(n/3) do
        seq,clock=request+i,(request+i)*.08
        sections({x=99.45,y=1.095,z=7.67},{})
        assert((result~=nil)==(i==math.ceil(n/3)))
    end
    local row={}
    for v in result:gmatch('%S+') do row[#row+1]=tonumber(v) end
    assert(#row==n*20+5 and row[2]==request and row[#row-1]==seq)
    for i=4,#row-2,40 do
        local k=row[i]
        assert(row[i+20]==-k-1)
        if k>=22000 then seen[k-22008]=true end
    end
end
"""+'\n'.join(lines)+"""
for j=-6,1 do assert(seen[j]) end
""")
