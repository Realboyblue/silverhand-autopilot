"""Execute the shipped CET marker recovery callback with scripted game signals."""
import ctypes as c
from ctypes.util import find_library
from pathlib import Path
import unittest


class CombatMarker(unittest.TestCase):
    def test_tap_writes_complete_destination_or_explicit_roam(self):
        production=(Path(__file__).parent/'trip.lua').read_text().split('local function requestDrive')[0]
        self.execute(production+"""
valid=true
style,clock,seq,epoch=2,3,91,5
prefs={race=true,slide=true,cinematic=true}
gamedataVehicleType={Car=1,Bike=2}
local q={x=10.25,y=-5,z=13.75}
local map={GetManuallyTrackedMappinID=function() return 1 end,
           GetMappin=function() if q then return {GetWorldPosition=function() return q end} end end}
Game={GetPlayer=function() return {} end,GetMappinSystem=function() return map end}
GetMountedVehicle=function() return {IsPlayerDriver=function() return true end,IsAutoDriveModeEnabled=function() return false end,
  GetVehicleType=function() return 1 end,GetEntityID=function() return {hash=42} end} end
local payload
write=function(file,line) assert(file=='request') payload=line end
toggle()
assert(payload=='5-91-42-1 5 91 42 29 0 1 1 10.25 -5 13.75 5-91-42-1')
pending,token,q=false,nil,nil
toggle()
assert(payload=='5-91-42-2 5 91 42 29 0 1 1 0 0 0 5-91-42-2')
""")

    def execute(self,sequence):
        library=find_library('lua5.4')
        if not library:
            self.skipTest('optional Lua 5.4 test runtime')
        lua=c.CDLL(library)
        lua.luaL_newstate.restype=c.c_void_p
        lua.lua_tolstring.restype=c.c_char_p
        vm=c.c_void_p(lua.luaL_newstate())
        self.assertTrue(vm)
        try:
            lua.luaL_openlibs(vm)
            status=lua.luaL_loadstring(vm,sequence.encode()) or lua.lua_pcallk(vm,0,0,0,0,None)
            if status:
                self.fail(lua.lua_tolstring(vm,-1,None).decode())
        finally:
            lua.lua_close(vm)

    def test_same_column_floor(self):
        from build import render
        production=render().split('-- Sample a bounded patch')[0]
        self.execute(production+"""
Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
local function hit(z,n) return {position={z=z},normal={x=.001,y=-.002,z=n}} end
local first,second=hit(18.78,-.999),nil
local calls=0
local sq={SyncRaycastByCollisionGroup=function(_,a,b,g)
    assert(a.x==3 and a.y==7 and a.x==b.x and a.y==b.y and g=='Static')
    assert(a.z>18.9 and b.z<18.65)
    calls=calls+1
    return second~=nil,second
end}
local function query() return deckFace(sq,'Static',3,7,first,18.8) end
assert(query()==first)
for _,bad in ipairs({hit(18.78,.42),hit(18.69,1),hit(18.83,1)}) do
    second=bad
    assert(query()==first)
end
second=hit(18.78,1)
assert(query().normal.z==.999)
second=hit(18.781,-.999)
assert(query().normal.x==-.001 and query().normal.y==.002)
first=hit(18.78,-.75)
assert(query()==first)
first=hit(19.12,-1)
assert(query()==first)
first=hit(18.82,.99)
assert(query()==first and calls==7)
""")

    def test_stationary_hint_never_changes_marker_or_interrupts_trip(self):
        production=(Path(__file__).parent/'trip.lua').read_text().split('local function finish(')[0]
        self.execute(production+"""
local notices,key=0,''
Game={GetPlayer=function() return {SetWarningMessage=function(_,m) notices=notices+1 end} end}
SimpleMessageType={Autodrive=1}
prefs={johnny=true}
local v={x=0,y=0}
local car={GetEntityID=function() return {hash=13} end,GetLinearVelocity=function() return v end}
local q={x=10.0,y=20.0,z=30.2}
local tag=table.concat({1,'13',q.x,q.y,q.z},' ')
io.open=function() return {read=function() return key end,close=function() end} end
epoch,seq=1,36
local function check(k)
    assert(recoverPin(q,{},car)==q)
    assert(notices==k)
end
key='1 '..tag..' above 1';check(0)
key='36 '..tag..' above 35';check(0)
key='36 '..tag..' above 36';token='active';check(0)
token=nil
epoch=2;check(0)
epoch=1;v.x=2;check(0)
v.x=0;check(1)
check(1)
q.z=31;check(1)
""")

    def test_marker_sequences_in_lua(self):
        production=(Path(__file__).parent/'trip.lua').read_text().split('local function finish(')[0]
        self.execute(production+"""
local hunting,combat,weapon=false,false,false
local pl={IsInCombat=function() return combat end,
          PSIsInDriverCombat=function() return weapon end}
local police={IsChasingPlayer=function() return hunting end}
Game={GetScriptableSystemsContainer=function()
    return {Get=function() return police end}
end}
local car={GetEntityID=function() return {hash=42} end}
token,vehicle='example',42
original={x=110,y=455,z=34}
local replacement={x=99,y=0,z=2}
assert(recoverPin(nil,pl,car)==nil)
for index=1,3 do
    hunting,combat,weapon=index==1,index==2,index==3
    retained=false
    assert(recoverPin(nil,pl,car)==original)
    assert(recoverPin({x=0,y=0,z=0},pl,car)==original)
    hunting,combat,weapon=false,false,false
    assert(recoverPin(nil,pl,car)==original)
    assert(recoverPin(replacement,pl,car)==replacement)
    vehicle=43
    assert(recoverPin(nil,pl,car)==nil)
    vehicle=42
end
token=nil
assert(recoverPin(nil,pl,car)==nil)
""")

    def test_observer_hitch_does_not_bypass_ownership(self):
        from build import render
        update=render().split('local valid=false',1)[1].split('    valid=ok and r')[0]+'    valid=ok and r'
        self.execute("""
local valid=false
local paths,epoch,seq,clock=true,1,0,0
local off,seen,samples,driver,hp=0,0,0,true,100
local function revoke() off=off+1;epoch=epoch+1 end
local function write(k,v)
    if k=='frame' then seen=seen+1 end
    if k=='err' then error(v) end
end
local function listen(k,f) advance=f end
local function scan() samples=samples+1 end
local function surface() end
local function sections() end
local function no() return false end
local function one() return 1 end
local function pos() return {x=1,y=2,z=3} end
local a={IsPreGame=no,IsGamePaused=no,IsTimeDilationActive=no,
    IsPlayerDriver=function() return driver end,IsAutoDriveModeEnabled=no,
    IsReplacer=no,IsPerformingSceneAnimation=no,IsInQuestOrScenePhysicsState=no,
    Get=function(self) return self end, GetBool=no,GetInt=one,GetBlackboard=function(self) return self end,
    GetStatPoolValue=function() return hp end,GetEntityID=function() return {hash=55} end,
    GetMappin=no,GetManuallyTrackedMappinID=one,GetWorldPosition=pos,
    GetLinearVelocity=pos,GetWorldForward=pos,AreFrontWheelsCentered=no,IsInAir=no,GetTotalMass=one}
local function mock() return a end
Game={GetSystemRequestsHandler=mock,GetTimeSystem=mock,GetPlayer=mock,
      GetBlackboardSystem=mock,GetStatPoolsSystem=mock,GetMappinSystem=mock}
CName={new=no}
GetMountedVehicle=mock
PlayerPuppet={GetSceneTier=one}
GetAllBlackboardDefs=function() return {UI_System={},PhotoMode={},Vehicle={}} end
gamedataStatPoolType={}
""" + update + """
end)
advance(.03)
advance(.270)
advance(.2891266)
assert(valid and off==0 and seen==3 and samples==3)
advance(.600)
assert(not valid and off==1 and seen==3)
advance(.03)
driver=false
advance(.289)
assert(not valid and off==2)
driver=true
advance(.03)
hp=0
advance(.270)
assert(not valid and off==3)
""")

class PowerAdvice(unittest.TestCase):
    def test_only_one_fresh_full_send_frame(self):
        code=(Path(__file__).parent/'trip.lua').read_text().split("listen('onUpdate'",1)[0]
        CombatMarker.execute(self,"""
function listen() end
function registerHotkey() end
Game={GetPlayer=function() return {IsInCombat=function() return true end} end}
""" + code + """
valid=true;vehicle=13;observedCar='13';active=true;token='run'
tripEpoch=1;epoch=1;seq=50;lastAck=48;tripProfile='Full Send';handling='rush'
threat=true;clock=2;lastMotion={epoch=1,dt=.03,sampled=2}
local line='run 49 power run'
io.open=function() return {read=function() return line end,close=function() end} end
os.clock=function() return clock end
feedback()
assert(api.powerRoom('13') and not api.powerRoom('14'))
tripProfile='Precision';assert(not api.powerRoom('13'));tripProfile='Full Send'
clock=2.020;assert(not api.powerRoom('13'))
seq=51;lastMotion.sampled=clock;feedback();assert(not api.powerRoom('13'))
line='run 50 power run';lastMotion.dt=.09;feedback();assert(not api.powerRoom('13'))
seq=52;line='run 51 power run';lastMotion.dt=.03;feedback();assert(api.powerRoom('13'))
active=false;assert(not api.powerRoom('13'))
""")

class FramePublication(unittest.TestCase):
    def test_new_frame_replaces_one_line_and_revocation_truncates(self):
        production=(Path(__file__).resolve().parents[1]/'independent'/'observer.lua').read_text().split('-- Opt in')[0]
        CombatMarker.execute(self,production+"""
local original=io.open
local disk,opens=nil,0
io.open=function(name,mode)
    assert(name=='frame')
    if mode=='w' then disk='' else assert(mode=='r+' and disk and #disk>0) end
    local pending
    return {write=function(_,line,extra)
        assert(not pending)
        pending=line..(extra or '')
        if mode=='r+' then assert(#disk>0 and #pending==767) end
        return true
    end,close=function()
        disk=pending..disk:sub(#pending+1)
        opens=opens+1
        return true
    end}
end
write('frame','OFF 1')
write('frame','65 sample with optional info 65')
write('frame','66 short 66')
assert(disk:match('^66 short 66%s+$'))
assert(not pcall(write,'frame','67 '..string.rep('x',800)))
write('frame','OFF 2')
assert(disk=='OFF 2\\n' and opens==4)
io.open=original
""")
