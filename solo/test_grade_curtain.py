"""Aimed far rays use same-frame ground. Aiming never proves clearance."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest
import test_horizon
import test_pin
from corridor import curtain_grade
from sensors import Body


def sample(grade=0.,pitch=.0244,bodies=(),survey=True,speed=37,bike=False,posts=()):
    h=test_horizon.Horizon()
    s,p,sensor=h.create(speed=speed,bike=bike,bodies=bodies,surveys=posts)
    sensor.passing_survey=survey and not bike
    sensor.scene.ground=lambda q,z:grade*q.real
    sensor.scene.strip=lambda q,f,z:[(grade*q.real,0.)]*9
    p.road.deck=[grade*j for j in range(len(p.road.deck))]
    for n in range(1,6):
        s=replace(s,seq=n,t=n/30,fz=pitch)
        scan=sensor.observe(s)
    assert p.c.accept(s,sensor.road)
    p.c.world.refresh(s,sensor.world)
    p.c.rays(s,0,scan)
    return s,p,scan


class GradeCurtain(unittest.TestCase):
    def test_pitch_only_record_is_not_a_grade_sweep(self):
        h=test_horizon.Horizon()
        for grade in (0.,.015,-.025):
            s,p,scan=sample(grade)
            self.assertEqual(scan[30],2000000001+(.5 if not grade else .25))
            self.assertAlmostEqual(p.c.measured_pitch,grade)
            self.assertGreater(h.check(s,p).room,245)
            scan[30]=2000000001
            p.c.rays(s,0,scan)
            self.assertIsNone(p.c.measured_pitch)
            self.assertLess(h.check(s,p).room,86)
            scan[30]+=.25 if not grade else .5
            p.c.rays(s,0,scan)
            self.assertLessEqual(p.c.visible(s),86)

    def test_grade_fan_can_only_shorten_original_hits(self):
        for kind in (0,1,2,3):
            s,p,scan=sample(bodies=[Body(1,126+0j,1,.42,kind=kind)])
            self.assertTrue(120<scan[31]<126)
            self.assertLess(test_horizon.Horizon().check(s,p).room,126)
        # An elevated object in the original pitch fan remains a veto.
        _,_,scan=sample(bodies=[Body(2,101+0j,1,.42+101*.0244,kind=3),
                               Body(1,126+0j,1,.42,kind=3)])
        self.assertTrue(97<scan[31]<101)
        # Survey posts are positive physical returns independent of actors.
        posts=SimpleNamespace(cells=[(0.,0.,0.,113.,.6)])
        _,_,scan=sample(posts=(posts,))
        self.assertTrue(112<scan[31]<113)
        _,_,scan=sample(bodies=[Body(1,32+0j,1,.42)])
        self.assertEqual(scan[30],2000000001)

    def test_no_aim_without_a_coherent_current_deck(self):
        for k,z in ((2,-999),(1,-999),(12,4.),(7,.18),(13,.23)):
            values=[0.]*15
            values[k]=z
            self.assertIsNone(curtain_grade(values,.42,.0244))
        for kw in (dict(survey=False),dict(speed=29),dict(bike=True)):
            s,p,scan=sample(**kw)
            self.assertEqual(scan[30]%1,0.)
            self.assertIsNone(p.c.measured_pitch)

    def test_missing_support_and_crest_are_still_vetoes(self):
        h=test_horizon.Horizon()
        for deck in (True,False):
            s,p,_=sample()
            if deck:
                p.road.deck[101]=1
            else:
                p.c.rows[112].ground=[(-999.,0.)]*9
            self.assertLess(h.check(s,p).room,112)

    def test_actual_lua_fan_aim_and_nearest_hit(self):
        text=(Path(__file__).resolve().parents[1]/'independent'/'observer.lua').read_text()
        body=text[text.index('local function curtainGrade'):text.index('local recoverPin')]
        test_pin.CombatMarker().execute(body+"""
sprint={epoch=1,stamp=1,long=true,token=987654321}
seq,clock,epoch=1,0,1
Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
local groups
CName={new=function(g)
    assert(not groups[g],g)
    groups[g]=true
    return g
end}
local counts,mode,asphalt
local function bumper(hash,x)
    local entity={GetEntityID=function() return {hash=hash} end}
    return true,{position={x=x,y=0},GetHitEntity=function() return entity end}
end
local grade=0
local sq={SyncRaycastByCollisionGroup=function(_,a,b,g)
    assert(groups[g])
    if asphalt and g=='Static' then
        if a.x==58 and b.x==280 then
            return true,{position={x=100,y=a.y,z=asphalt=='roof' and .7 or 0},normal={z=asphalt=='wall' and .1 or 1}}
        end
        if a.x==106 and a.x==b.x and asphalt=='ledge' then return false end
        if a.x==96 and b.x==106 and asphalt=='post' then return true,{} end
        if a.x==2.85 and b.x==280 then return false end
    end
    if asphalt=='ped' and g=='Character' and a.x==58 and b.x==280 then
        return true,{position={x=79,y=0,z=0},normal={z=1}}
    end
    if a.x==b.x and a.y==b.y then
        return true,{position={z=a.x*grade},normal={z=1}}
    end
    if mode and a.y==0 and b.y==0 and g=='Vehicle' then
        if a.x==2.85 and b.x==280 then
            return bumper(mode=='foreign' and 88 or 13,2.9)
        elseif a.x==280 and b.x==2.85 then
            if mode=='missing' then return false end
            if mode=='blocked' then return bumper(17,49) end
            return bumper(13,mode=='far' and 23 or 3.1)
        end
    end
    if b.x==280 then
        if expectedAim then assert(math.abs(b.y-a.y-expectedAim*(b.x-a.x))<1e-6) end
        counts=counts+1
        local extra=a.x<4
        local slope=extra and grade or (asphalt and -.011 or .0244)
        assert(math.abs(b.z-1.1-280*slope)<1e-6)
        if g=='Static' then
            return true,{position={x=extra and 107 or 172,y=0}}
        end
    end
    return false
end}
Game={GetPlayer=function() return {} end,GetSpatialQueriesSystem=function() return sq end,
      TSQ_ALL=function() return {} end,
      GetTargetingSystem=function() return {GetTargetParts=function() return false end} end}
Game['TSQ_ALL;']=Game.TSQ_ALL
local payload
function write(key,line)
    if key=='scan' then
        payload={}
        for a in line:gmatch('%S+') do payload[#payload+1]=tonumber(a) end
    end
end
local function probe()
    counts,groups=0,{}
    scan({GetEntityID=function() return {hash=13} end},{x=0,y=0,z=.42},{x=1,y=0,z=asphalt and -.011 or .0244})
    assert(groups.Static and groups.Terrain and groups.Vehicle and groups.Character)
    assert(#payload==(expectedAim and 36 or 35))
    if expectedAim then assert(math.abs(payload[33]-expectedAim)<1e-7) end
end
probe()
assert(counts==49 and payload[31]==2987654321 and payload[32]==172)
mountedSurvey,expectedAim=true,.02
centreline={epoch=1,stamp=0,token=sprint.token,{x=115,y=2,z=0,fx=1,fy=.02}}
probe()
centreline={epoch=1,stamp=0,token=sprint.token,
    {x=5,y=-2,z=0,fx=1,fy=0},{x=115,y=-.9,z=0,fx=1,fy=.023}}
expectedAim=.01
probe()
centreline.token,expectedAim=1,nil
probe()
centreline=nil
passingSurvey=true
for _,v in ipairs({0,.015,-.025}) do
    grade=v
    probe()
    assert(counts==98 and payload[31]==2987654321+(v==0 and .5 or .25) and payload[32]==107)
end
for _,case in ipairs({'foreign','missing','blocked','far','self'}) do
    mode=case
    probe()
    assert(payload[32]==(case=='self' and 107 or 58))
end
mode,grade=nil,0
for _,case in ipairs({'roof','wall','ledge','post','ped','road'}) do
    asphalt=case
    probe()
    assert(payload[32]==(case=='road' and 300 or case=='ped' and 79 or 100),case)
end
passingSurvey=false
probe()
assert(payload[32]==100)
""")
