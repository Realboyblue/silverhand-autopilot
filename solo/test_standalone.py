"""The packaged Lua and Python host are tested without touching the game."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

import build
import launch
import test_pin
from test_network import lane


class Events(unittest.TestCase):
    def test_full_entry_compiles_and_exports(self):
        test_pin.CombatMarker().execute("""
local events,keys={},{}
function registerForEvent(event,fn) assert(not events[event]); events[event]=fn end
function registerHotkey(key,title,fn) assert(not keys[key]); keys[key]=fn end
local api=(function()
""" + build.render() + """
end)()
assert(keys.SilverhandAutopilotRide and keys.SilverhandAutopilotStyle)
assert(not api.isDriving('42'))
assert(events.onUpdate and events.onInit and events.onShutdown)
""")

    def test_trip_edges_and_ownership(self):
        source = (build.ROOT/'solo/trip.lua').read_text().removesuffix('return api\n')
        test_pin.CombatMarker().execute("""
local events,keys,seen={},{},{}
function listen(event,fn) events[event]=fn end
function registerHotkey(key,title,fn) keys[key]=fn end
local valid,observedCar,clock,epoch,seq=true,'42',0,4,5
local files={}
function write(k,v) files[k]=v end
function revoke() epoch=epoch+1 end
io.open=function(k)
    if files[k] then return {read=function() return files[k] end,close=function() end} end
end
local native,hot,velocity=false,false,0
local function no() return false end
local car={IsPlayerDriver=function() return true end,
    IsAutoDriveModeEnabled=function() return native end,GetVehicleType=function() return 1 end,
    GetLinearVelocity=function() return {x=velocity,y=0} end,GetEntityID=function() return {hash=42} end}
local player={IsInCombat=function() return hot end, PSIsInDriverCombat=no}
Game={GetPlayer=function() return player end,
      GetMappinSystem=function() return {GetManuallyTrackedMappinID=no,GetMappin=no} end}
function GetMountedVehicle() return car end
gamedataVehicleType={Car=1,Bike=2}
local function capture(e) table.insert(seen,e) end
function GetMod(name)
    if name=='SilverhandDriverModels' then return {onDriveEvent=function(e) e.vehicle='bad';error('bad listener') end} end
    if name=='SilverhandPersonality' then return {onDriveEvent=capture} end
    if name=='SilverhandHandling' then return {getResponse=function(id)
        return {version=1,vehicleId=id,verified=false,profile='arcade'} end} end
end
""" + source + """
local ride=keys.SilverhandAutopilotRide
local function advance(t,event)
    clock,seq=t,seq+1
    if event then files.response=token..' '..seq..' '..event..' '..token end
    events.onUpdate()
end
events.onInit()
native=true;ride();assert(not token)
native=false;velocity=12;ride()
assert(pending and token:match('%-roll$') and not api.isDriving('42'))
velocity=0
local id=token
files.response='other 5 drive other'
advance(.2);assert(#seen==0)
advance(1,'block')
assert(api.isDriving('42') and not api.isDriving('43'))
advance(2,'block')
advance(3,'drive')
advance(4,'block')
advance(5,'drive')
advance(6,'pass')
advance(8,'drive')
advance(9,'recovery')
hot=true
impactAt=seq+1
advance(10,'drive')
hot=false
advance(11,'drive')
advance(12,'arrived')
assert(not api.isDriving('42') and files.request=='OFF')
local expected={'start','blocked','pass','clear','recovery','collision','combat','escape','arrival'}
assert(#expected==#seen)
for n,e in ipairs(seen) do
    assert(e.kind==expected[n] and e.trip==id and e.vehicle=='42' and e.v==1)
    assert(e.controller=='independent' and e.profile=='Johnny' and e.handling=='arcade')
end
local count=#seen
for _,ending in ipairs({'hand','fail','disconnected','offroad','overlay','shutdown','invalid','lost','cancel','unanswered'}) do
    ride()
    assert(token~=id)
    local trip=token
    if ending~='unanswered' then advance(clock+.1,'drive'); count=count+1 end
    if ending=='overlay' then events.onOverlayOpen()
    elseif ending=='shutdown' then events.onShutdown()
    elseif ending=='invalid' then valid=false;advance(clock+.1);valid=true
    elseif ending=='lost' then seq=seq+30;advance(clock+.1)
    elseif ending=='cancel' then ride()
    elseif ending=='unanswered' then advance(clock+7)
    else advance(clock+.1,ending) end
    events.onShutdown()
    count=count+1
    assert(#seen==count and seen[count].trip==trip and seen[count].kind=='stop')
    assert(not api.isDriving('42') and not token and files.request=='OFF')
end
GetMod=nil
ride();advance(clock+.1,'drive');assert(api.isDriving('42') and handling=='stock')
ride();assert(not api.isDriving('42'))
""")


class Distribution(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)
        self.config=self.root/'host.local.toml'
        self.config.write_text((build.ROOT/'host.example.toml').read_text())
        (self.root/'lanes.json').write_text(json.dumps({'lanes':[lane(1,0,0,180)]}))
        build.stage(self.root/'game')

    def test_additional_controller_veto(self):
        with self.assertRaises(ValueError):
            build.stage(self.root/'game')
        old=self.root/'game'/build.MOD/'../RoadPilot/init.lua'
        old.parent.mkdir()
        old.write_text('')
        with self.assertRaisesRegex(ValueError,'previous controller'):
            launch.config(self.config)

    def test_no_nesting_by_accident(self):
        data=launch.config(self.config)
        with self.assertRaisesRegex(ValueError,'nested display'):
            launch.prepare(data,3,4)
        with patch.object(launch,'check_window'),patch.object(Path,'glob',return_value=[Path('js0')]):
            with self.assertRaisesRegex(ValueError,'disconnect'):
                launch.prepare(data,3,None)

    def test_archive_is_self_contained_and_reproducible(self):
        archive=build.package(self.root)
        checksum=archive.with_suffix('.zip.sha256').read_text().split()[0]
        self.assertEqual(hashlib.sha256(build.package(self.root).read_bytes()).hexdigest(),checksum)
        with zipfile.ZipFile(archive) as z:
            self.assertFalse(any(name.endswith(('.json','.archive','.csv','.sock','.so','.dll')) for name in z.namelist()))
            self.assertEqual(z.read(build.MOD+'/init.lua'),build.render().encode())
            z.extractall(self.root/'release')
        host=self.root/'release'/build.PRODUCT
        process=subprocess.run([sys.executable,'-B',host/'launch.py','check','--config',self.config],
            cwd=self.root,capture_output=True,text=True,env={'PATH':os.environ['PATH']})
        self.assertEqual(process.returncode,0,process.stderr)
        self.assertIn('1 lanes',process.stdout)
        self.assertFalse((self.root/'session').exists())
        subprocess.run([sys.executable,'-B','-c',
            "import launch,engine,pad,slide,terminal,alternates,reversal"],cwd=host,
            env={'PATH':os.environ['PATH']},check=True)
