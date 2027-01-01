"""Disarmed observer, handling activity and closed-loop timing regressions."""
from dataclasses import replace
from itertools import repeat
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

import drive
import transport
import test_pin
from pilot import powered_response
from rollout import run
from scenarios import Body,Case,Network,Scene,start
from sector import Sectors
from sensors import Sensor


def highway(queue=()):
    lanes=[dict(id=i+2,width=4.8,flags=17,group=1,points=[[-30,i*4.8,0],[1250,i*4.8,0]],
                exits=[],incoming=[]) for i in (-1,0,1)]
    traffic=[Body(j+1,x+0j,1,.42,speed=10,velocity=10+0j) for j,x in enumerate(queue)]
    return Case(12,'long',start(0j,0,1,1150+0j,0),traffic,Scene(Network(lanes)))


class Delivery(TestCase):
    def test_sensor_clock(self):
        case=highway()
        for full,speed,dt,spacing in ((True,22,.054,3),(True,22,.038,3),(True,22,.033,4),
                                       (True,17,.054,4),(False,22,.054,4)):
            sensor=Sensor(case.scene,[])
            sensor.full_send_car=full
            sensor.sprint,sensor.long=(1,1,1),True
            samples=[]
            for seq in range(1,13):
                frame=replace(case.start,t=seq*dt,seq=seq,vx=speed,dt=dt)
                if sensor.observe(frame)[0]==seq:
                    samples.append(seq)
            self.assertEqual(samples,list(range(1,13,spacing)))

    def test_braking_does_not_skip_a_scan(self):
        case=highway()
        sensor=Sensor(case.scene,[])
        sensor.full_send_car=True
        sensor.sprint,sensor.long=(1,1,1),True
        updates=[]
        for seq in range(1,10):
            s=replace(case.start,t=seq*.054,seq=seq,vx=19 if seq<=5 else 17,dt=.054)
            if sensor.observe(s)[0]==seq:
                updates.append(seq)
        self.assertEqual(updates,[1,4,8])
        lua=(Path(__file__).parents[1]/'independent/observer.lua').read_text()
        tick=lua[lua.index('    local rapid=mountedSurvey'):lua.index('    local refreshed=',lua.index('    local rapid=mountedSurvey'))]
        test_pin.CombatMarker().execute("""
local mountedSurvey,scanSeq,scanTime=true
local sprint={long=true}
for seq=1,9 do
    local clock,v=seq*.054,{x=seq<=5 and 19 or 17,y=0}
"""+tick+"""
    assert(trafficTick==(seq==1 or seq==4 or seq==8))
    if trafficTick then scanSeq,scanTime=seq,clock end
end
""")

    def test_activity_is_scoped(self):
        lua=Path(__file__).with_name('trip.lua').read_text().split('local function emit')[0]
        test_pin.CombatMarker().execute(lua+"""
vehicle,active=41,true
assert(activeAssist('41')==nil)
local r={version=1,profile='arcade',vehicleId='41'}
function GetMod(name)
    assert(name=='SilverhandHandling')
    return {getResponse=function(id) return r end}
end
assert(activeAssist('41')==2 and activeAssist('40')==nil)
r.profile='rush'
assert(activeAssist('41')==4)
r.profile='send'
assert(activeAssist('41')==5)
r.profile='unknown'
assert(activeAssist('41')==nil)
r.profile='arcade'
r.version=2
assert(activeAssist('41')==nil)
r.version,r.vehicleId=1,'40'
assert(activeAssist('41')==nil)
r.vehicleId,active='41',false
assert(activeAssist('41')==nil)
""")

    def test_snapshot_requires_agreement_and_does_not_read_through_off(self):
        raw=b'27 epoch car 1 .04 0 0 .42 20 0 0 1 0 0 100 1 0 2 1 0 1800 5 6 7 27'
        new=raw.replace(b'27',b'28')
        with TemporaryDirectory() as d, (Path(d)/'f').open('wb') as disk, patch.object(transport,'FRAME') as frame:
            stream=frame.open.return_value.__enter__.return_value
            stream.fileno.return_value=disk.fileno()
            stream.read.side_effect=[raw,new,new]
            self.assertEqual(transport.read_frame(live=True)[0],'28')
            for samples in ([raw,b'OFF 3',new,new], [raw,b'',new,new], [raw,new]*20):
                stream.read.side_effect=samples
                with self.assertRaises(ValueError):
                    transport.read_frame(live=True)

    def test_optional_field_and_echo(self):
        prefix='27 epoch car 1 .04 0 0 .42 20 0 0 1 0 0 100 1 0 2 1 0 1800 5 6 7 '
        with TemporaryDirectory() as d, patch.object(transport,'FRAME',Path(d)/'frame'):
            for suffix,code in [('27',0),('1 27',1),('2 27',2),('3 27',3),('5 27',5),('6 27',6),('4 27',4)]:
                transport.FRAME.write_text(prefix+suffix)
                frame=drive.state(transport.read_frame(live=True))
                self.assertEqual(drive.identity(frame),('epoch','car',5,6,7))
                self.assertEqual(frame.assist,code)
            for invalid in ('2 26','7 27','nan 27','1 1 27'):
                transport.FRAME.write_text(prefix+invalid)
                with self.assertRaises(ValueError):
                    transport.read_frame(live=True)
        new=replace(frame,seq=28,t=1.04,vx=20.36)
        self.assertAlmostEqual(powered_response(new,frame),9)
        for changes in (dict(assist=0),dict(assist=6),dict(assist=1),dict(air=1),dict(gear=3),
                        dict(seq=29),dict(t=1.09),dict(hp=99),dict(brake=.4)):
            self.assertEqual(powered_response(replace(new,**changes),frame),5.)

    def test_intervals(self):
        self.assertEqual(run(highway(),intervals=[.04,.6])['reason'],'observer expired')
        self.assertEqual(run(highway(),intervals=[.04])['reason'],'timing exhausted')

    def test_sustained_pass(self):
        result=run(highway([90,135,212]),'full',hoon=True,intervals=repeat(.054),sectors=Sectors())
        self.assertTrue(result['arrived'] and result['completed'],result)
        self.assertEqual(result['contact_count'],0)
        self.assertEqual(result['sectors']['moving_passes'],3)
        self.assertGreater(result['peak'],150)

    def test_escape_requires_fresh_separation_from_every_unit(self):
        from pursuit import pulling_away
        from traffic import Actor,World
        s=replace(highway().start,t=4.,vx=34.,gear=4)
        w=World()
        w.stamp=s.t
        rear=Actor(-30+2j,27,1,.42,True,4.,.3,pursuing=True)
        self.assertTrue(pulling_away(w,s,(rear,)))
        for change in (dict(pos=20),dict(pos=-10),dict(velocity=35),dict(velocity=25+3j),
                       dict(heading=-1),dict(turn_rate=.4),dict(stamp=3.96),
                       dict(police=False),dict(pursuing=False)):
            self.assertFalse(pulling_away(w,s,(rear,replace(rear,**change))))
        self.assertFalse(pulling_away(w,replace(s,t=4.16),(rear,)))

    def test_distinct_bends_need_a_recovered_straight(self):
        from bends import _arc,_strip
        bend=[(100+0j,1.)]
        _arc(bend,1.5,32)
        p,f=bend[-1]
        bend.extend((p+n*f,f) for n in range(2,145,2))
        _arc(bend,-1.5,32)
        p,f=bend[-1]
        pin=p+80*f
        net=Network([_strip(1,[(-25,1),bend[0]],12),_strip(2,bend,12),
                     _strip(3,[bend[-1],(pin+28*f,f)],12)])
        case=Case(0,'linked',start(0j,0.,1+0j,pin,0.),[],Scene(net))
        trace=[]
        result=run(case,'full',hoon=True,trace=trace)
        self.assertTrue(result['arrived'] and result['contact_count']==0,result)
        pulses=[j for j,x in enumerate(trace) if x[8] and x[4]>8]
        starts=[j for j in pulses if j-1 not in pulses]
        self.assertEqual(len(starts),2)
        a,b=(trace[j] for j in starts)
        self.assertGreater(b[0]-a[0],2)
        self.assertLess(a[5]*b[5],0)
        self.assertTrue(all(trace[j][6:9]==(0,0,1) for j in pulses))
