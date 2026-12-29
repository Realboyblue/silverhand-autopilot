"""Drive the actual Corridor request and World decoder through Sensor."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest

from sensors import Body
import test_horizon
import test_pin


def sample(*,bodies=(),posts=(),edit=None,pitch=-.04,enabled=True,lead=True):
    if lead:
        bodies=[*bodies,Body(99,34+0j,1,.42+34*pitch)]
    s,p,sensor=test_horizon.Horizon().create(bike=False,bodies=bodies,surveys=posts)
    sensor.passing_survey=enabled
    def strip(q,f,z):
        cells=[(pitch*q.real,0.)]*9
        if edit:
            edit(q,cells)
        return cells
    sensor.scene.strip=strip
    sensor.scene.ground=lambda q,z:pitch*q.real
    for n in range(1,6):
        s=replace(s,t=n/30,seq=n,fz=pitch)
        sensor.observe(s)
    p.c.world.refresh(s,sensor.world)
    return s,p.c,sensor


class SensorArc(unittest.TestCase):
    def test_consistent_hill_is_not_a_blind_chassis_ray(self):
        _,c,_=sample(pitch=.265)
        self.assertEqual(c.world.arc,(1,268,0))
        self.assertEqual(c.world.gaps[1],0)
        self.assertEqual(c.world.outbound[1],0)
        def broken(q,cells):
            if q.real==86:
                cells[7]=(q.real*.265+.12,0.)
        self.assertIsNone(sample(edit=broken,pitch=.265)[1].world.arc)
        self.assertIsNone(sample(pitch=.31)[1].world.arc)

    def test_lua_and_sensor_agree_on_first_blocked_chord(self):
        tile=SimpleNamespace(cells=[(-4.8,0.,0.,120.,3.65)])
        s,c,sensor=sample(posts=[tile])
        payload=sensor.world.split()[-1]
        self.assertEqual(payload,'R1:112')
        source=(Path(__file__).resolve().parents[1]/'independent'/'observer.lua').read_text()
        begin=source.index('local function opposite()')
        opposite=source[begin:source.index("local gap={'gap'}",begin)]
        records=','.join(
            f'{{station={i},x={p.real},y={p.imag},fx={f.real},fy={f.imag},'
            f'z={z},left={left},outer={outer}}}'
            for i,p,f,z,left,outer in sensor.arc_line[3])
        test_pin.CombatMarker().execute("""
local passingSurvey,epoch,seq,clock=true,1,5,5/30
local seen={{99,34,0,0,0,0,0,1,0,4}}
local sprint={long=true,token=1,stamp=1}
local p,f={x=0,y=0},{x=1,y=0}
local Vector4={new=function(x,y,z) return {x=x,y=y,z=z} end}
local layers={Static='Static',Vehicle='Vehicle',Character='Character'}
local sq={SyncRaycastByCollisionGroup=function(_,a,b,group)
    assert(math.abs(a.z-(.78-.04*a.x))<1e-6)
    return group=='Static' and a.y==3.65 and a.x<120 and b.x>=120
end}
local line={epoch=1,stamp=1/30,token=1,"""+records+"}\n"+opposite+
            f"assert(opposite()=='{payload}')\nclock=.5\nassert(opposite()==nil)")

    def test_two_long_batches_then_expiry(self):
        s,c,sensor=sample()
        self.assertEqual(c.world.arc,(1,268,0))
        self.assertEqual(c.world.outbound[1],0)
        sensor.bodies.append(Body(1,144+3.65j,1,.42-.04*144))
        c.ask(s,0)
        for n in range(6,14):
            s=replace(s,t=n/30,seq=n)
            sensor.observe(s)
            if n==9:
                c.world.refresh(s,sensor.world)
                self.assertEqual(c.world.arc,(1,138,138))
        c.world.refresh(s,sensor.world)
        self.assertIsNone(c.world.arc)

    def test_hit_stops_at_previous_station_on_grade(self):
        for kind in (0,1,2,3):
            for y in (2.55,3.65,4.75):
                b=Body(1,120+1j*y,1,.42-.04*120,kind=kind,half=.15,wide=.15)
                _,c,sensor=sample(bodies=[b])
                self.assertEqual(c.world.arc,(1,112,0))
                if kind!=3:
                    self.assertIn('1',c.world.observed)
                _,c,_=sample(bodies=[replace(b,z=b.z+8)])
                self.assertEqual(c.world.arc,(1,268,0))
        tile=SimpleNamespace(cells=[(-4.8,0.,0.,120.,3.65)])
        self.assertEqual(sample(posts=[tile])[1].world.arc,(1,112,0))

    def test_missing_or_incoherent_rows_cannot_bridge(self):
        for index,z in ((4,-999.),(6,-999.),(7,-999.),(7,.21),(4,.36)):
            def hole(q,cells):
                if q.real==86:
                    cells[index]=(z,0.)
            self.assertIsNone(sample(edit=hole,pitch=0.)[1].world.arc)
        def late(q,cells):
            if q.real==151:
                cells[6]=(-999.,0.)
        self.assertEqual(sample(edit=late)[1].world.arc,(1,138,0))

    def test_near_flank_age_direction_token_and_epoch(self):
        near=Body(1,5+3.65j,1,.42)
        self.assertEqual(sample(bodies=[near])[2].world.split()[-1],'0')
        self.assertIsNone(sample(lead=False)[1].world.arc)
        self.assertIsNone(sample(enabled=False)[1].world.arc)
        s,c,sensor=sample()
        self.assertIsNone(sensor.opposite(s,18,1))
        self.assertIsNone(sensor.opposite(s,0,1j))
        self.assertIsNone(sensor.opposite(replace(s,t=.55),0,1))
        self.assertIsNone(sensor.opposite(replace(s,epoch='2'),0,1))
        c.token=123
        c.ask(s,0)
        s=replace(s,seq=6,t=.2)
        sensor.observe(s)
        self.assertIsNone(sensor.opposite(s,0,1))
