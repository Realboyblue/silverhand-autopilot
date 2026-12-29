"""The simulation retains contacts even when a shallow scrape can separate."""
from cmath import exp
from dataclasses import replace
from unittest import TestCase, main
from unittest.mock import patch

from rollout import Vehicle, impacts, run
from scenarios import fixture
from sensors import Body, Sensor, beam, glance, overlap


class GlanceTests(TestCase):
    def setUp(self):
        self.case=fixture(1,'clear')
        self.s=replace(self.case.start,x=0.,y=0.,t=.04,dt=.04,fx=1.,fy=0.,vx=11.,vy=1.,gear=1)
        self.prev=replace(self.s,x=-.44,y=-.04,t=0.)
        self.b=Body(1,2.01j,1.,.42,speed=8.,velocity=8.)
        self.old=replace(self.b,p=self.b.p-.32)
        self.rec=dict(mode='johnny',contacts=[])
        self.car=Vehicle(self.s)
        self.sensor=Sensor(self.case.scene,[self.b])

    def resolve(self,point=0j):
        return impacts(self.car,self.prev,self.sensor,[(self.b,self.old,point)],self.rec,2.5,1.04)

    def test_side_brush_separates_and_loses_motion(self):
        self.assertIsNone(self.resolve())
        state=self.car.state
        self.assertLess(state.planar,self.s.planar)
        self.assertLess(state.vy,0)
        self.assertLess(self.car.slip,0)
        self.assertFalse(overlap(complex(state.x,state.y),1.,2.5,1.04,self.b))
        self.assertTrue(self.rec['collision'])
        self.assertEqual(self.rec['contacts'],[dict(kind='vehicle',severity='minor',
                         time=.04,normal_mps=1.,relative_mps=10**.5)])
        self.assertEqual(self.b.p,2.01j)

    def test_light_prop_absorbs_impulse_and_stays_visible(self):
        self.s=replace(self.s,vx=1.,vy=0.)
        self.prev=replace(self.s,x=-.04,t=0.)
        self.car=Vehicle(self.s)
        self.b=Body(2,2.68,1.,.42,kind=3,half=.2,wide=.2,prop_mass=8.)
        self.old=replace(self.b)
        self.sensor=Sensor(self.case.scene,[self.b])
        self.assertIsNone(self.resolve())
        self.assertEqual(self.rec['contacts'][0]['kind'],'prop')
        self.assertAlmostEqual(self.car.state.vx*1800+8*self.b.velocity.real,1800)
        self.assertLess(self.car.state.vx,1.)
        self.assertGreater(self.b.velocity.real,self.car.state.vx)
        self.assertFalse(overlap(self.car.state.x,1.,2.5,1.04,self.b))
        pushed=self.b.p
        for i in range(20):
            self.b.advance(.04*i,.04)
        self.assertGreater(self.b.p.real,pushed.real)
        self.assertEqual(self.b.velocity,0j)
        self.assertTrue(self.b.visible)
        self.assertLess(beam(0,10,self.b),1.)
        self.assertIn(self.b,self.sensor.static)

    def test_no_static_police_pedestrian_or_implicit_prop(self):
        for kind,tag in ((3,None),(3,50.),(1,8.),(2,8.)):
            b=Body(2,2.68,1.,.42,kind=kind,half=.2,wide=.2,prop_mass=tag)
            s=replace(self.s,vx=1.,vy=0.)
            self.assertIsNone(glance(replace(s,x=-.04,t=0.),s,b,b,2.5,1.04))

    def test_unsafe_or_unresolved_is_terminal(self):
        for changes in (dict(vy=1.51),dict(vx=16.1),dict(air=1),dict(vy=-1.),dict(t=.1)):
            self.assertIsNone(glance(self.prev,replace(self.s,**changes),self.old,self.b,2.5,1.04))
        for changes in (dict(p=1.93j),dict(p=4.8+2.01j),dict(f=-1.),dict(track=object())):
            self.assertIsNone(glance(self.prev,self.s,self.old,replace(self.b,**changes),2.5,1.04))
        self.assertIsNone(glance(self.prev,self.s,replace(self.old,visible=False),self.b,2.5,1.04))
        self.assertEqual(self.resolve(.002j),'traffic contact')
        self.assertEqual(self.rec['contacts'][0]['severity'],'unknown')

    def test_no_new_support_or_wall_overlap(self):
        with patch.object(self.case.scene,'ground',return_value=-999.):
            self.assertEqual(self.resolve(),'traffic contact')
        self.assertEqual(self.car.state,self.s)
        self.rec['contacts'].clear()
        self.sensor.bodies.append(Body(2,-1.26j,1.,.42,kind=3,half=.2,wide=.2))
        self.assertEqual(self.resolve(),'traffic contact')
        self.assertEqual(self.car.state,self.s)

    def test_precision_and_bike_are_terminal(self):
        self.rec['mode']='precision'
        self.assertEqual(self.resolve(),'traffic contact')
        self.rec['contacts'].clear()
        self.rec['mode']='full'
        self.car=Vehicle(self.s,bike=True)
        self.assertEqual(self.resolve(),'traffic contact')

    def test_simultaneous_contacts_cannot_continue(self):
        hits=[(self.b,self.old,0j),(replace(self.b,kind=1),self.old,0j)]
        self.assertTrue(impacts(self.car,self.prev,self.sensor,hits,self.rec,2.5,1.04))
        self.assertEqual([r['severity'] for r in self.rec['contacts']],['severe','severe'])
        self.assertEqual(self.car.state,self.s)

    def test_completed_trip_keeps_collision_evidence(self):
        self.case.start=replace(self.s,t=0.,vx=8.5,vy=0.)
        f=exp(-.1j)
        # The rear quarter clears the slow car before another impact.
        touch=1.04+.99*f.real+2.35*abs(f.imag)
        self.case.bodies=[Body(1,complex(-3.6,touch+.01*abs(f.imag)),f,.42,speed=1.)]
        result=run(self.case,'johnny')
        self.assertTrue(result['arrived'] and result['collision'])
        self.assertEqual(result['contact_count'],1)
        self.assertEqual(result['contacts'][0]['severity'],'minor')
        self.assertFalse(result['nearest'])

    def test_rollout_records_repeated_contact(self):
        self.case.start=replace(self.s,t=0.,vy=0.)
        self.case.bodies=[Body(1,2.31j,exp(-.12j),.42,speed=8.)]
        for mode in ('johnny','full','precision'):
            result=run(self.case,mode,limit=.25)
            self.assertEqual(result['reason'],'traffic contact')
            self.assertTrue(result['collision'])
            self.assertFalse(result['arrived'])
            expected=['unknown'] if mode=='precision' else ['minor','severe']
            self.assertEqual([e['severity'] for e in result['contacts']],expected)
            self.assertEqual(result['contact_count'],len(expected))
            self.assertEqual(self.case.bodies[0].p,2.31j)


if __name__=='__main__':
    main()
