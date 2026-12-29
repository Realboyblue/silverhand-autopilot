"""Deterministic exercises and veto checks. No device or game access."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import test_pin
from bends import Case,Scene,Network,start,_arc,_strip
from rollout import run
import math
from slide import Slide
from corridor import Row
from style import Profile


def corner(width=12,r=32,sign=1,runout=70):
    bend=[(100+0j,1.)]
    _arc(bend,sign*1.5,r)
    p,f=bend[-1]
    pin=p+runout*f
    net=Network([_strip(1,[(-25,1),bend[0]],width),
                 _strip(2,bend,width),
                 _strip(3,[bend[-1],(pin+28*f,f)],width)])
    return Case(0,'turn',start(0j,0.,1+0j,pin,0.),[],Scene(net),False,'',(1,2,3),'fixture')


def prepared():
    road=NS(k=[.031]*141,junction=[float('inf')]*141,split={},deck=[0.]*141)
    world=NS(stamp=1.,seq=5,tracks={},gaps={-1:3,1:3})
    rows={j:Row(j,1.,[(0.,0.)]*9) for j in range(41,80,4)}
    corridor=NS(world=world,rows=rows,ramp=-1,parking=False,crests={},transient=[],hits={})
    planner=NS(best=NS(curve=NS(goal=0.,offset=lambda i:0.),width=12.),swaps=[],waiting={},threats=[],retries=0)
    profile=Profile.parse('37','0','hoon','1')
    p=NS(road=road,c=corridor,i=40,end=140,planner=planner,hold_station=None,why='range',
         yaw=.37,steer=-.56,plan_time=1.,profile=profile)
    s=replace(start(0j,0.,1+0j,120+0j,0.),t=1.,seq=5,vx=14.,gear=1,gas=.2,brake=0.)
    return p,s


def step(p,s,slip=.01,pedals=(.5,0,0)):
    return p.slide.command(p,s,slip,0.,0.,.031,56.,pedals)


class SlideTest(unittest.TestCase):
    def test_identity(self):
        prefix=(Path(__file__).parent/'trip.lua').read_text().split('local function requestDrive')[0]
        test_pin.CombatMarker().execute(prefix+"""
valid=true
style,clock,seq,epoch=3,3,91,5
prefs={race=true,slide=true,cinematic=true}
gamedataVehicleType={Car=1,Bike=2}
local q={x=22,y=11,z=1}
local map={GetManuallyTrackedMappinID=function() return 1 end,
           GetMappin=function() return {GetWorldPosition=function() return q end} end}
Game={GetPlayer=function() return {} end,GetMappinSystem=function() return map end}
local model='other'
TweakDBID={new=function(s) return s end}
GetMountedVehicle=function() return {IsPlayerDriver=function() return true end,IsAutoDriveModeEnabled=function() return false end,
  GetRecordID=function() return model end,
  GetVehicleType=function() return 1 end,GetEntityID=function() return {hash=42} end} end
local payload
write=function(file,line) assert(file=='request') payload=line end
toggle()
assert(payload=='5-91-42-1 5 91 42 37 0 1 1 22 11 1 5-91-42-1')
pending,token=false,nil
model='Vehicle.v_sport2_quadra_type66_nomad_tribute'
toggle()
assert(payload=='5-91-42-2 5 91 42 37 0 hoon 1 22 11 1 5-91-42-2')
pending,token,style=false,nil,2
toggle()
assert(payload=='5-91-42-3 5 91 42 29 0 hoon 1 22 11 1 5-91-42-3')
""")

    def test_only_explicit_hoon(self):
        for params in [('37','1','hoon','1'),('22','0','hoon','1'),('37','0','hoon','0')]:
            with self.assertRaises(ValueError):
                Profile.parse(*params)
        for speed in ('22','29','37'):
            self.assertFalse(Profile.parse(speed,'0','1','1').hoon)

    def test_veto(self):
        for veto in ('actor','edge','fork','stale','braking','gap','unknown','straight','counter'):
            p,s=prepared()
            p.slide=Slide()
            if veto=='actor': p.c.world.tracks[1]=object()
            if veto=='edge': p.c.rows[49].ground[2]=(-999,0.)
            if veto=='fork': p.road.junction[40]=35
            if veto=='stale': p.c.world.stamp=.6
            if veto=='braking': s=replace(s,brake=.2)
            if veto=='unknown': s=replace(s,brake=-1)
            if veto=='gap': p.c.world.gaps[1]=0
            if veto=='straight': p.road.k[40]=0
            if veto=='counter': p.road.k[65]=-.03
            self.assertEqual(step(p,s),((.5,0,0),False),veto)

    def test_distant_pin_still_requires_a_supported_turn_and_braking_room(self):
        for veto in ('none','hold','kerb','intermediate','near','offset','short','brake','edge','actor'):
            p,s=prepared()
            p.why='goal'
            p.road.goal,p.road.end=120+0j,p.end
            p.planner.brake,p.planner.power,p.planner.lag=6.,5.,.27
            if veto=='hold': p.hold_station=120
            if veto=='kerb': p.road.kerb_bound=1.25
            if veto=='intermediate': p.road.end+=1
            if veto=='near': p.road.goal=28+0j
            if veto=='offset': p.road.stop_bound=.8
            if veto=='short': p.road.k[54]=0.
            if veto=='brake': p.planner.brake=2.
            if veto=='edge': p.c.rows[49].ground[2]=(-999,0.)
            if veto=='actor': p.c.world.tracks[1]=object()
            _,pulse=Slide().command(p,s,.01,0.,0.,.031,72.,(.3,0,0))
            self.assertEqual(pulse,veto=='none',veto)

    def test_right_bend_with_distant_pin_in_view(self):
        trace=[]
        result=run(corner(sign=-1,runout=38),'full',trace=trace,hoon=True)
        self.assertTrue(result['arrived'])
        self.assertFalse(result['collision'])
        pulse=[r for r in trace if r[4]>8 and r[8]]
        self.assertGreater(len(pulse),1)
        self.assertTrue(all(r[5]>.36 and r[6:9]==(0,0,1) and
                            r[-1].startswith('goal,') for r in pulse))
        self.assertGreaterEqual(float(pulse[0][-1].split(',')[8]),68)

    def test_release_and_power_ramp(self):
        for cause in ('brake','gap','slip','actor'):
            p,s=prepared()
            p.slide=Slide()
            self.assertEqual(step(p,s),((0,0,1),True))
            s=replace(s,t=1.03,seq=7 if cause=='gap' else 6)
            request=(0,.7,0) if cause=='brake' else (.5,0,0)
            if cause=='actor': p.c.transient.append(1)
            cmd,pulse=step(p,s,.15 if cause=='slip' else 0.,request)
            self.assertFalse(pulse)
            self.assertEqual(cmd,(0,request[1],0))
            s=replace(s,t=1.42,seq=17)
            value=step(p,s)[0][0]
            self.assertTrue(0<value<.5)
            self.assertEqual(step(p,replace(s,t=2.)),((.5,0,0),False))

    def test_steering_and_hand_only_during_pulse(self):
        trial=[]
        r=run(corner(),'full',trace=trial,hoon=True)
        self.assertTrue(r['arrived'])
        self.assertFalse(r['collision'])
        pulse=[i for i,x in enumerate(trial) if x[8] and x[4]>8]
        self.assertGreater(len(pulse),1)
        self.assertEqual(pulse,list(range(min(pulse),max(pulse)+1)))
        self.assertTrue(all(trial[i][5]<-.36 and trial[i][6:9]==(0,0,1) for i in pulse))
        dt=trial[max(pulse)+1][0]-trial[min(pulse)][0]
        self.assertTrue(.25<dt<.38)
        slip=[abs(float(x[-1].split(',')[5])) for x in trial if len(x[-1].split(','))>6]
        self.assertTrue(4<math.degrees(max(slip))<10)
        self.assertLess(slip[-1],.04)
