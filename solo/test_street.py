"""Disarmed checks for the optional read-only Street contract."""
from pathlib import Path
import unittest
from unittest.mock import patch
import os
import test_pin
from transport import require_plant


class Street(unittest.TestCase):
    def test_plant_requires_matching_request_even_at_arm(self):
        stock=['0']*25
        street=stock[:-1]+['6','0']
        require_plant('a',stock)
        for token in ('a-street',b'a-street-roll'):
            require_plant(token,street)
            with self.assertRaises(ValueError):
                require_plant(token,stock)
        with self.assertRaises(ValueError):
            require_plant('a',street)
        with self.assertRaises(ValueError):
            require_plant('a-street',stock[:-1]+['5','0'])

    def test_configured_plant_cannot_be_silently_absent(self):
        with patch.dict(os.environ,SILVERHAND_PHYSICS='street'):
            with self.assertRaises(ValueError):require_plant('a',['0']*25)
        with patch.dict(os.environ,SILVERHAND_PHYSICS='standard'):
            with self.assertRaises(ValueError):require_plant('a-street',['0']*24+['6','0'])

    def test_tap_pins_authority_and_rejects_change(self):
        code=Path(__file__).with_name('trip.lua').read_text().split('local function requestDrive')[0]
        test_pin.CombatMarker().execute(code+"""
valid=true
style,clock,seq,epoch=2,3,91,5
gamedataVehicleType={Car=1,Bike=2}
Game={GetPlayer=function()return {} end,
      GetMappinSystem=function()return {GetManuallyTrackedMappinID=function()return 7 end,
          GetMappin=function() return nil end}end}
GetMountedVehicle=function() return {IsPlayerDriver=function()return true end,
 IsAutoDriveModeEnabled=function()return false end,GetVehicleType=function()return 1 end,
 GetEntityID=function()return {hash=42} end}end
local off=false
write=function(file,line) if line=='OFF' then off=true end end
assert(readPlant('42'))
local wall=1.05
os.clock=function()return wall end
local snap={stamp=1.0,tick=45,vehicle='42',profile='street',leased=true,drive=2,mask=4,
    implementation='jolt-hybrid',losses=0}
local pilot={streetContract='street-xinput-1',getStreetFrame=function() local t={} for k,v in pairs(snap)do t[k]=v end return t end}
local writer
GetMod=function(name)
    if name=='SilverhandDynamics' then return pilot end
    if name=='SilverhandHandling' then return writer end
end
assert(readPlant('42'))
assert(activeAssist('42')==6)
assert(not readPlant('42'))
snap.tick=46
assert(readPlant('42'))
toggle()
assert(token=='5-91-42-1-street' and tripStreet)
snap.tick=47;snap.stamp=1.03
assert(readPlant('42',.03))
snap.tick=48;snap.stamp=1.04;snap.losses=1
assert(not readPlant('42',.01))
revoke=function()end
cancel('hand')
assert(off and not token and not api.isDriving('42'))
assert(not readPlant('99'))
snap.profile='sport'
assert(not readPlant('42'))
snap.profile='street';snap.mask=0
assert(not readPlant('42'))
snap.mask=20
writer={}
assert(not readPlant('42'))
writer=nil;pilot=nil
assert(not readPlant('42'))
""")

class StreetWire(unittest.TestCase):
    def test_pad_revokes_before_wrong_plant_or_manual_action(self):
        from test_lease_lifecycle import Rig,frame,tick,GAS
        def hybrid(n):
            a=frame(n).split()
            return ' '.join(a[:-1]+['6',a[-1]])
        for raw,manual,reason in ((frame(3),None,'ownership'),(hybrid(3),'host','manual'),
                                  (hybrid(3),'game','manual'),(hybrid(3),'controller','controller')):
            rig=Rig()
            with self.assertRaisesRegex(ValueError,reason):
                rig.run(tick(30,2,raw=hybrid(2)),tick(60,3,raw=raw,manual=manual),
                        initial=hybrid(1),token='test-street')
            self.assertEqual(rig.output,[(30,GAS)])

class StreetContinuity(unittest.TestCase):
    """A terminal Street loss cannot be repaired by a fresh acknowledgement."""

    def test_observer_passes_game_interval(self):
        observer = (Path(__file__).resolve().parents[1]/'independent/observer.lua').read_text()
        self.assertIn('local state=readPlant(out[3],dt,q)', observer)
        self.assertLess(observer.index("if state=='suspended' then return true end"),
                        observer.index("write('frame',packet)"))

    def test_both_clocks_and_explicit_reengagement(self):
        trip = Path(__file__).with_name('trip.lua').read_text()
        test_pin.CombatMarker().execute("""
local now=1
os.clock=function()return now end
local messages,events,records,keys,out={},{},{},{},{}
local answer,snapshot,driver,pin
local car={IsPlayerDriver=function()return true end,GetVehicleType=function()return 1 end,
  IsAutoDriveModeEnabled=function()return false end,GetEntityID=function()return {hash=42}end,
  GetLinearVelocity=function()return {x=0,y=0} end}
local player={SetWarningMessage=function(_,s)table.insert(messages,s)end,
    IsInCombat=function()return false end,PSIsInDriverCombat=function()return false end}
Game={GetPlayer=function()return player end,
  GetMappinSystem=function()return {GetManuallyTrackedMappinID=function()return 7 end,
          GetMappin=function()return pin end}end}
SimpleMessageType={};gamedataVehicleType={Car=1,Bike=2}
GetMountedVehicle=function()return car end
local function sample(tick,stamp,loss)
    return {vehicle='42',tick=tick,stamp=stamp,losses=loss or 0,drive=4,mask=5,leased=true,
            profile='street',implementation='jolt-hybrid'}
end
local bridge={streetContract='street-xinput-1',getStreetFrame=function()return snapshot end}
GetMod=function(name)if name=='SilverhandDynamics' then return bridge end end
listen=function(name,callback)events[name]=callback end
registerHotkey=function(name,_,callback)keys[name]=callback end
write=function(name,msg)if name=='request' then out[#out+1]=msg end end
revoke=function()valid=false;epoch=epoch+1 end
timing=true
io.open=function(path,mode)
    if path=='response' then return {read=function()return answer end,close=function()end} end
    if mode=='a' then return {write=function(_,row)
        if path=='street-loss.csv' then
            assert(out[#out]=='OFF')
            records[#records+1]=row
        end
    end,close=function()end} end
end
valid,clock,seq,epoch,observedCar=true,1,11,2,'42'
local function launch()
"""+trip+"""
end
driver=launch()
local function request(pending)
    valid=true;seq=seq+1;now=1
    snapshot=sample(seq,now)
    assert(readPlant('42',.03))
    keys.SilverhandAutopilotRide()
    local id=out[#out]:match('^(%S+)')
    assert(id:find('street'))
    if answer then events.onUpdate();assert(not driver.isDriving('42')) end
    answer=id..' '..seq..' drive '..id
    if not pending then events.onUpdate();assert(driver.isDriving('42')) end
end
local goal={x=78,y=7,z=9}
pin={GetWorldPosition=function()return goal end}
nativeDrive=0
for _,dt in ipairs({.22030448913574,.22077040374279}) do
    for _,fault in ipairs({'ok','mask','drive','stale','generation','tick','profile',
            'vehicle','pin','gone','long','autodrive','pending','paused','clock'}) do
        request(fault=='pending')
        local id=out[#out]
        local target=goal
        seq=seq+1
        now=1.256
        snapshot=sample(seq,1.227)
        snapshot.drive=6;snapshot.mask=7
        if fault=='mask' then snapshot.mask=5 end
        if fault=='drive' then snapshot.drive=4 end
        if fault=='stale' then snapshot.stamp=1.15 end
        if fault=='generation' then snapshot.losses=1 end
        if fault=='tick' then snapshot.tick=seq+1 end
        if fault=='profile' then snapshot.profile='other' end
        if fault=='vehicle' then snapshot.vehicle='99' end
        if fault=='pin' then target={x=78,y=7,z=10} end
        if fault=='gone' then target=nil end
        if fault=='autodrive' then nativeDrive=1 end
        if fault=='paused' then snapshot.stamp=1 end
        if fault=='clock' then now=1.4;snapshot.stamp=1.39 end
        valid=readPlant('42',fault=='long' and .36 or dt,target)
        events.onUpdate()
        nativeDrive=0
        if fault=='ok' then
            assert(valid and out[#out]==id and driver.isDriving('42'))
            seq=seq+1;now=now+.03
            snapshot=sample(seq,now)
            snapshot.drive=7;snapshot.mask=8
            assert(readPlant('42',.03,target))
            keys.SilverhandAutopilotRide()
            assert(out[#out]=='OFF' and not driver.isDriving('42'))
        else
            assert(not valid and out[#out]=='OFF' and not driver.isDriving('42'),fault)
        end
    end
end
-- Trial 99. The timestamp gap follows the long frame by one callback.
for _,fault in ipairs({'clear','cancel','mask','drive','generation','skip','stale','pin'}) do
    request(false)
    seq=seq+1;now=1.186
    snapshot=sample(seq,1.150)
    snapshot.drive=6;snapshot.mask=7
    assert(readPlant('42',.036879,goal)=='suspended')
    assert(not driver.isDriving('42'))
    events.onUpdate()
    if fault=='cancel' then
        keys.SilverhandAutopilotRide()
    else
        seq=seq+1;now=1.217
        snapshot=sample(seq,1.189)
        snapshot.drive=8;snapshot.mask=9
        if fault=='generation' then snapshot.losses=1 end
        if fault=='drive' then snapshot.drive=6 end
        if fault=='mask' then snapshot.mask=7 end
        if fault=='skip' then snapshot.tick=seq+1 end
        if fault=='stale' then snapshot.stamp=1.15 end
        valid=readPlant('42',.031,fault=='pin' and {x=79,y=7,z=9} or goal)
        events.onUpdate()
        if fault=='clear' then
            assert(valid==true and driver.isDriving('42'))
            keys.SilverhandAutopilotRide()
        end
    end
    assert(out[#out]=='OFF' and not driver.isDriving('42'),fault)
end
-- Trial 91. The observer runs before the publisher on the hitch.
for _,fault in ipairs({'clear','cancel','generation','missing','mask','pin','late','skip','stale'}) do
    request(false)
    seq=seq+1;now=1.270;snapshot=nil
    assert(readPlant('42',.23116861283779,goal)=='suspended')
    assert(not driver.isDriving('42'))
    events.onUpdate()
    if fault=='cancel' then
        keys.SilverhandAutopilotRide()
        assert(out[#out]=='OFF' and not driver.isDriving('42'))
    else
        seq=seq+1;now=1.301
        snapshot=sample(seq-1,1.274)
        snapshot.drive=7;snapshot.mask=9
        if fault=='generation' then snapshot.losses=1 end
        if fault=='mask' then snapshot.mask=5 end
        if fault=='missing' then snapshot=nil end
        if fault=='late' then now=1.36 end
        if fault=='skip' then seq=seq+1 end
        if fault=='stale' then snapshot.stamp=1.19 end
        valid=readPlant('42',.031,fault=='pin' and {x=79,y=7,z=9} or goal)
        events.onUpdate()
        if fault=='clear' then
            assert(valid==true and driver.isDriving('42'))
            keys.SilverhandAutopilotRide()
        end
        assert(out[#out]=='OFF' and not driver.isDriving('42'),fault)
    end
end
-- Trial104. A still-visible pre-reset sample cannot authorize input.
for _,fault in ipairs({'ok','cancel','noreset','link','other','pin','oldgeneration','same'}) do
    request(false)
    local prior=seq
    local dt=.15106190741062
    local proof={previousStamp=1,stamp=1.048,tick=prior+1,id='42',at=1.186,generation=1,dt=dt}
    bridge.getStreetReset=function()return proof end
    seq=seq+1;now=1.185;snapshot=sample(seq,1.048)
    snapshot.drive=6;snapshot.mask=7
    assert(readPlant('42',dt,goal)=='suspended' and not driver.isDriving('42'))
    events.onUpdate()
    if fault=='cancel' then
        keys.SilverhandAutopilotRide()
    else
        seq=seq+1;now=1.222;snapshot=nil
        if fault=='noreset' then proof=nil end
        if fault=='link' then proof.previousStamp=.99 end
        if fault=='other' then proof.stamp=1.046 end
        if fault=='same' then
            snapshot=sample(prior+1,1.210)
            snapshot.drive=8;snapshot.mask=9
        end
        valid=readPlant('42',.037,fault=='pin' and {x=79,y=7,z=9} or goal)
        events.onUpdate()
        if fault=='ok' or fault=='oldgeneration' then
            assert(valid=='suspended' and not driver.isDriving('42'))
            seq=seq+1;now=1.261;snapshot=sample(prior+2,1.240,fault=='ok' and 1 or 0)
            valid=readPlant('42',.039,goal)
            events.onUpdate()
            if fault=='ok' then
                assert(valid==true and driver.isDriving('42'))
                keys.SilverhandAutopilotRide()
            end
        end
    end
    assert(out[#out]=='OFF' and not driver.isDriving('42'),fault)
    bridge.getStreetReset=nil
end
-- Trial 92. An explicit duration-only reset can seed -> configure ->
-- show advancing native counters before a new Street sample exists.
for _,fault in ipairs({'ahead','badlink','skipped','ok','cancel','pin','unrelated','stale','double','mask','timeout','scope','owner','missing'}) do
    request(false)
    local prior=seq
    local proof={stamp=1,tick=prior,id='42',at=1.28,generation=1,dt=.260}
    if fault=='ahead' or fault=='badlink' or fault=='skipped' then
        proof.previousStamp,proof.stamp,proof.tick=1,1.036,prior+1
    end
    bridge.getStreetReset=function()return proof end
    now=1.28;seq=seq+1;snapshot=nil
    assert(readPlant('42',.260,goal)=='suspended')
    events.onUpdate()
    now=1.323;seq=seq+1
    assert(readPlant('42',.043,goal)=='suspended' and not driver.isDriving('42'))
    events.onUpdate()
    if fault=='cancel' then
        keys.SilverhandAutopilotRide()
    else
        now=1.366;seq=seq+1
        assert(readPlant('42',.043,goal)=='suspended')
        events.onUpdate()
        now=1.409;seq=seq+1
        snapshot=sample(proof.tick+1,1.37,1)
        if fault=='badlink' then proof.previousStamp=.99 end
        if fault=='skipped' then proof.tick=prior+2 end
        if fault=='unrelated' then proof.at=1.29 end
        if fault=='scope' then proof.tick=prior+1 end
        if fault=='stale' then snapshot.stamp=1.30 end
        if fault=='double' then snapshot.losses=2 end
        if fault=='mask' then snapshot.mask=0 end
        if fault=='timeout' then now=1.5 end
        if fault=='owner' then snapshot.leased=false end
        if fault=='missing' then proof=nil end
        valid=readPlant('42',.043,fault=='pin' and {x=79,y=7,z=9} or goal)
        events.onUpdate()
        if fault=='ok' or fault=='ahead' then
            assert(valid==true and driver.isDriving('42'))
            seq=seq+1;now=1.45;snapshot=sample(proof.tick+2,1.42,1)
            assert(readPlant('42',.041,goal))
            keys.SilverhandAutopilotRide()
        end
    end
    assert(out[#out]=='OFF' and not driver.isDriving('42'),fault)
    bridge.getStreetReset=nil
end
pin=nil
for _,pending in ipairs({false,true}) do
    for _,case in ipairs({
        {.164891,.03,.144,'frame'}, -- Observer first, old but visible snapshot.
        {.150,.03,.13,'frame'},
        -- Observed city interruption. The publisher supplied no snapshot.
        -- The game interval must still take priority, even with a fresh sample.
        {.22030448913574,0,.246,'frame',0,true},
        {.22030448913574,.246,.246,'frame'},
        {.14601,.150,.150,'continuity'}, -- Publisher first, fresh snapshot after gap.
        {.10,.173,.173,'continuity'},
        {.03,.03,.18,'age'}, {.03,.05,.03,'age'},
        {.04,.03,.03,'generation',1}, {.03,.03,.03,'missing'},
    }) do
        request(pending)
        now=1+case[3];seq=seq+1
        snapshot=sample(seq,1+case[2],case[5])
        if case[4]=='missing' or case[6] then snapshot=nil end
        local count=#records
        valid=readPlant('42',case[1]);assert(not valid)
        events.onUpdate()
        assert(#records==count+1 and records[#records]:find(','..case[4]..','))
        if case[6] then assert(records[#records]:find(',1,-,1.246,0,-',1,true)) end
        assert(messages[#messages]:find('Take control') and out[#out]=='OFF')
        local n=#out
        now=now+.03;seq=seq+1;snapshot=sample(seq,now)
        valid=readPlant('42',.03);assert(valid)
        events.onUpdate()
        assert(not driver.isDriving('42') and #out==n)
    end
end
request(false)
now=1.149;seq=seq+1;snapshot=sample(seq,now)
valid=readPlant('42',.149);assert(valid)
events.onUpdate();assert(driver.isDriving('42'))
local count=#records
keys.SilverhandAutopilotRide()
assert(out[#out]=='OFF' and not driver.isDriving('42') and #records==count)
""")


class StreetGapPad(unittest.TestCase):
    def test_same_trip_new_motion_only(self):
        from test_lease_lifecycle import Rig,frame,tick,GAS,ZERO
        def hybrid(n,dt=.03):
            a=frame(n,dt=dt,v=29 if n>1 else 0).split()
            return ' '.join(a[:-1]+['6',a[-1]])
        for dt in (.22030448913574,.22077040374279):
            for manual in (None,'host','game','request'):
                rig=Rig()
                def run():
                    rig.run(tick(20,2,raw=hybrid(2)),
                            tick(110,2,raw=hybrid(2),age=90,cmd=None),
                            tick(241,3,'0',raw=hybrid(3,dt)),
                            tick(270,4,'1',raw=hybrid(4)),
                            tick(302,5,'1',raw=hybrid(5),manual=manual),
                            initial=hybrid(1),token='test-street')
                expected=[(20,GAS),(110,ZERO)]
                if manual:
                    with self.assertRaisesRegex(ValueError,'manual|trip ended'):
                        run()
                else:
                    run()
                    expected.append((302,GAS))
                self.assertEqual(rig.output,expected)
                self.assertEqual(rig.messages,[b'armed',b'reset 1'])
