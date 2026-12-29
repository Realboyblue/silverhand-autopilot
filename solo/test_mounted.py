"""Engine-confirmed NPC seats keep their own collision and measurement rows."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import unittest

from lattice import objects
from passes import crossings
from traffic import World
from traffic_recording import load
import test_pin


def packet(seq,actors):
    prefix=[seq,seq/40,0,0,.42,1,0,0]+[0]*15
    for key,x,y,kind in actors:
        prefix.extend([key,x,y,.42,4,0,0,1,0,kind])
    return ' '.join(map(str,prefix))+' gap 1 1'


class Mounted(unittest.TestCase):
    def test_lua_actual_parent_required_in_each_scan(self):
        from build import render
        source=render()
        start=source.index('local function add(o')
        body=source[start:source.index('local query=',start)]
        test_pin.CombatMarker().execute("""
local id,seen,passingSurvey,mountedSurvey=99,{},true,true
local gamedataVehicleType={Car=1}
local Game={GetDynamicEntitySystem=function()
    return {IsTagged=function(_,entity,tag) return entity.hash==70 end}
end}
local function actor(key,vehicle)
    local a={id=key,x=4,y=.2,z=1,police=false,mass=1300,kind=1}
    function a:IsVehicle() return vehicle end
    function a:IsNPC() return not vehicle end
    function a:GetEntityID() return {hash=self.id} end
    function a:GetWorldPosition() return self end
    function a:GetWorldForward() return {x=1,y=0,z=0} end
    function a:GetVelocity() return {x=4,y=0,z=0} end
    function a:GetLinearVelocity() return self:GetVelocity() end
    function a:IsPrevention() return self.police end
    function a:GetTotalMass() return self.mass end
    function a:GetVehicleType() return self.kind end
    return a
end
local npc,car=actor(8,false),actor(9,true)
local parent=car
local calls=0
local function GetMountedVehicle(o)
    assert(o==npc)
    calls=calls+1
    return parent
end
""" +body+"""
local function sample(expected,pre)
    seen={}
    if pre then add(car) end
    add(npc)
    add(npc)
    assert(seen['8'][10]==expected)
    if expected==5 then assert(seen['9'][10]==(car.mass>=2600 and 0 or 4)) end
end
mountedSurvey=false;sample(2,true);assert(calls==0)
mountedSurvey=true;sample(5);sample(5,true);assert(calls==2)
add(actor(70,false));assert(not seen['70'] and calls==2)
parent=nil;sample(2,true)
parent=npc;sample(2)
parent=actor(99,true);sample(2)
parent=actor(8,true);sample(2)
parent=actor(7,false);sample(2);assert(not seen['7'])
parent={};sample(2)
parent=actor(6,true);parent.GetWorldPosition=function() error('gone') end;sample(2)
parent=car
car.x=7;sample(2);car.x=4
car.y=2;sample(2);car.y=.2
car.z=4;sample(2);car.z=1
car.kind=2;sample(2);car.kind=1
car.police=true;sample(2);car.police=false
car.mass=5000;sample(5);sample(5,true)
car.police=true;sample(2);car.police=false
local old=car.GetLinearVelocity
car.GetLinearVelocity=function() return {x=8,y=0,z=0} end;sample(2)
car.GetLinearVelocity=old;car.mass=1300
npc.police=true;sample(2);npc.police=false
car.GetLinearVelocity=function() error('unmeasured') end;sample(2)
GetMountedVehicle=function() error('missing') end;sample(2)
""")

    def test_full_sweep_and_expiry(self):
        w=World()
        npc=('npc',8.,.5,5)
        car=('car',8.,0.,4)
        def observe(seq,actors):
            s=SimpleNamespace(seq=seq,t=seq/40)
            self.assertTrue(w.refresh(s,packet(seq,actors)))
            return s
        s=observe(1,[npc,car])
        self.assertTrue(w.tracks['npc'].mounted and w.tracks['npc'].pedestrian)
        c=SimpleNamespace(world=w,hits={},transient=[])
        self.assertEqual(sorted(b.width for b in objects(c,s)),[.44,1.16])
        observe(5,[car,(*npc[:3],2)])
        self.assertFalse(w.tracks['npc'].mounted)
        observe(7,[('car',8.,0.,0),npc])
        self.assertTrue(w.tracks['npc'].mounted)
        self.assertFalse(w.tracks['car'].ordinary_car)
        observe(9,[car,npc])
        self.assertTrue(w.tracks['npc'].mounted)
        observe(13,[car])
        self.assertTrue(w.tracks['npc'].pedestrian)
        self.assertFalse(w.tracks['npc'].mounted)
        for seq,parent in ((17,[]),(21,[('car',20.,0.,4)]),(25,[('car',8.,0.,1)])):
            observe(seq,[npc,*parent])
            self.assertFalse(w.tracks['npc'].mounted)
        s=observe(29,[car,npc])
        s.t+=.2
        self.assertFalse(w.refresh(s,packet(29,[car,npc])))
        self.assertFalse(w.tracks['npc'].mounted)

    def test_lead_brakes_to_a_stop_before_crossing(self):
        lines=[packet(i,[('car',x,2.9 if x>=6 else 3.8,4)]) for i,x in enumerate((9,6,3,1,-1,-4,-8))]
        self.assertEqual(list(crossings(lines))[0][-1],4.)
        # ret86pass counted the speed at acquisition even though the
        # vehicle was stationary while we drew level with it.
        for i in range(2,len(lines)):
            row=lines[i].split()
            row[27]='0'
            lines[i]=' '.join(row)
        self.assertEqual(list(crossings(lines))[0][-1],0.)

    def test_replay_and_crossings_keep_separate_classes(self):
        lines=[packet(i,[('car',x,2.6,4),('npc',x,2.6,5)])
               for i,x in ((1,8),(5,0),(9,-8))]
        self.assertEqual([row[0] for row in crossings(lines)],['car'])
        lines.append(packet(13,[('car',-9,2.6,0),('npc',-8,3.,2)]))
        with patch.object(Path,'read_text',side_effect=['0 0 0 0','\n'.join(lines)]):
            actors={b.key:b for b in load(Path('offline'),'trial')}
        self.assertEqual(actors['npc'].kind,2)
        self.assertEqual(actors['npc'].track.observed_kinds,(5,5,5,2))
        self.assertEqual(actors['car'].kind,0)
        self.assertEqual(actors['car'].track.observed_kinds,(4,4,4,0))
