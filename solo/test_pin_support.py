"""Parked advisory and the final measured hull, with no input device."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as Data
from unittest import TestCase

from corridor import Row
from engine import pin_hint
from network import Network
from scenarios import start
from terminal import evidence,stationary_support
from test_network import lane
import test_pin


class PinSupport(TestCase):
    def test_same_level_preview_and_inaccessible_deck(self):
        net=Network([lane(1,0,0,250),lane(2,0,20,250,z=5)])
        s=start(10+0j,0,1,150+21j,0)
        self.assertEqual(pin_hint(net,s),'below')
        self.assertEqual(pin_hint(net,replace(s,gy=12)),'nearS12')
        self.assertIsNone(pin_hint(net,replace(s,vx=1)))
        self.assertEqual(complex(s.gx,s.gy),150+21j)
        # A closer disconnected road cannot grant the suggestion.
        net=Network([lane(1,0,0,70),lane(2,80,0,250)])
        self.assertEqual(pin_hint(net,replace(s,gy=12)),'away')

    def test_parked_detour_requires_a_long_tight_chain(self):
        from unittest.mock import patch
        net=Network([lane(1,0,0,360)])
        s=start(10+0j,0,1,310+0j,0)
        net.tight={3}
        def hint(cost,key):
            with patch.object(net,'search',return_value=[(0,0,cost,[(key,0,30)])]):
                return pin_hint(net,s)
        self.assertEqual(hint(3100,3),'detour')
        self.assertIsNone(hint(3100,2))
        self.assertIsNone(hint(1100,3))

    def test_only_supported_stationary_hull_and_clear_traffic(self):
        s=replace(start(-1.6+.46j,10,1,.4+0j,10),t=3.,fx=.9934,fy=-.115)
        for case in ('ok','pedestrian','stale','raised','hole','deck','missing','moving'):
            rows={i:Row(i,2.8,[(10.,0.)]*18) for i in range(-8,9)}
            rows[1].ground[:5]=[(9.82,0.)]*5
            r=Data(f=[1],p=[0j],goal=.4+0j,deck=[10.]*7)
            c=Data(full_send_car=True,road=r,terminal=rows,hits={},transient=[],
                   world=Data(stamp=3.,tracks={},observed=set()))
            pose=s
            if case=='pedestrian':
                c.world.tracks[1]=Data(stamp=3.,pos=-.5+0j,heading=1,velocity=0,
                                        height=10.,pedestrian=True,error=.05)
            if case=='stale':rows[1].stamp=2.
            if case=='raised':rows[1].ground=[(10.3,0.)]*18
            if case=='hole':rows[1].ground[8]=(-999.,0.)
            if case=='deck':r.deck=[10.3]*7
            if case=='missing':del rows[1]
            if case=='moving':pose=replace(s,vx=2.)
            self.assertEqual(stationary_support(evidence(c,pose,s,False)),case=='ok',case)

    def test_advice_and_actual_stop_message_keep_original_marker(self):
        code=(Path(__file__).parent/'trip.lua').read_text().split('local function cancel(')[0]
        test_pin.CombatMarker.execute(self,code+"""
local text=''
Game={GetPlayer=function() return {SetWarningMessage=function(_,msg) text=msg end} end}
SimpleMessageType={Autodrive=1}
local car={GetLinearVelocity=function() return {x=0,y=0} end,
    GetEntityID=function() return {hash=13} end,
    GetWorldPosition=function() return {x=10,y=22.2} end}
GetMountedVehicle=function() return car end
local q={x=10,y=20,z=3}
epoch,seq=1,36
io.open=function() return {read=function() return '36 1 13 10 20 3 nearNE29 36' end,
    close=function() end} end
assert(recoverPin(q,{},car)==q)
assert(text:find('29 m NE',1,true))
active,original=true,q
finish('arrived')
assert(text:find('2.2 m from your pin',1,true) and q.x==10 and q.y==20 and q.z==3)
""")
