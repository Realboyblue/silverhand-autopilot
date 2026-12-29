"""Full Send must rebuild from scratch after losing its output lease."""
from dataclasses import replace
from pathlib import Path
import unittest

import test_horizon
import test_pin


class Reset(unittest.TestCase):
    def test_closed_loop_sensor_preempts_old_batch(self):
        s,p,sensor=test_horizon.Horizon().create(bike=False)
        s=replace(s,seq=1,t=.033)
        sensor.observe(s)
        self.assertIsNotNone(sensor.batch)
        p.invalidate(s)
        c=p.c
        c.request_survey(s,0)
        self.assertEqual(sensor.pending[2],-c.token)
        for n in (2,3,4):
            s=replace(s,seq=n,t=n/30)
            sensor.observe(s)
            self.assertEqual(c.accept(s,sensor.road),n==4)
        # The 21-row high-speed reset includes 18 ordinary rows plus rear strips.
        self.assertEqual(max(c.rows),164)
        self.assertEqual(len(c.rows),18)
        self.assertEqual(c.ready,4)
        self.assertEqual(c.last_scan,-1)
        c.request_survey(s,0)
        self.assertEqual(sensor.pending[2],c.token)

    def test_cet_emits_only_new_batch_after_reset(self):
        text=(Path(__file__).resolve().parents[1]/'independent'/'observer.lua').read_text()
        body=text[text.index('local batch,previous,centreline'):text.index('local function curtainGrade')]
        test_pin.CombatMarker().execute(body+"""
passingSurvey=true
epoch=3
Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
CName={new=function(g) return g end}
local sq={SyncRaycastByCollisionGroup=function(_,a,b,g)
    if a.x==b.x and a.y==b.y then return true,{position={z=0},normal={x=0,y=0,z=1}} end
    return false
end}
Game={GetSpatialQueriesSystem=function() return sq end}
local src,result
io.open=function() return {read=function() return src end,close=function() end} end
function write(name,data) assert(name=='road') result=data end
local function req(token)
    local a={'3',seq,token}
    for j=1,15 do
        for _,v in ipairs({j,j,0,1,0}) do a[#a+1]=v end
    end
    src=table.concat(a,' ')..' '..token
end
for j=1,4 do
    seq,clock=j,j/30
    if j==1 then req(123) end
    if j==2 then req(-234) end
    sections({x=0,y=0,z=.42},{})
    if j<4 then assert(not result) end
end
assert(result:match('^3 2 234 ') and result:match(' 4 234$'))
""")
