"""Road-following scans are distinct from chassis-aligned clearance."""
import unittest
from dataclasses import replace
from test_full_send import setup
from traffic import World


class OppositeGrade(unittest.TestCase):
    def test_steep_two_way_pass_through_to_stop(self):
        from scenarios import Case,Network,Scene,start
        from rollout import run
        from sensors import Body
        grade=.265
        lanes=[]
        for i in (0,1):
            points=[[-30,i*5,-30*grade],[540,i*5,540*grade]]
            if i:
                points.reverse()
            lanes.append(dict(id=i+1,width=5.,flags=17,group=1,points=points,
                              exits=[],incoming=[]))
        net=Network(lanes)
        lead=Body(1,52+0j,1,52*grade+.42,6,path=net.lanes[1],station=82)
        case=Case(42,'climb',start(0j,0,1,435,435*grade),[lead],Scene(net))
        trace=[]
        result=run(case,'full',limit=45,trace=trace,hoon=True)
        self.assertTrue(result['arrived'],result)
        self.assertFalse(result['collision'])
        # Verify crossing in road coordinates. On a steep grade a lead
        # six metres away is near the flat pass counter's height cutoff.
        beside=[y for t,x,y,*_ in trace if abs(x-52-6*t)<1.]
        self.assertTrue(beside and min(beside)>3.)
        self.assertTrue(any(x-52-6*t>10 and abs(y)<1. for t,x,y,*_ in trace))

    def test_rolling_lead_on_a_measured_pass_without_flat_rays(self):
        for distance,expected in ((0,False),(185,False),(210,True)):
            p,s=setup(speed=14)
            w=p.c.world
            w.outbound[1]=w.gaps[1]=0
            p.c.token=9
            w.arc=(9,230,distance)
            p.c.hits[1]=(30-3.65j,1,.42)
            a=w.tracks['car']
            a.pos=20+0j
            a.velocity=8+0j
            o=p.plan(s,0,0,0,0)
            self.assertEqual(o.curve.goal==3.65,expected)
            if expected:
                self.assertGreater(o.limit,19.)
                self.assertIn((s.seq,0,o.curve),p.outbound)
                self.assertEqual(o.reason,'range')

    def test_token_pair_and_invalidations(self):
        _,s=setup()
        w=World()
        def feed(seq,tag):
            a=[seq,seq*.03,0,0,0,1,0,-.105]+[0]*15+['gap',1,tag]
            w.refresh(replace(s,seq=seq,t=seq*.03),' '.join(map(str,a)))
        feed(1,'R9:209')
        self.assertEqual(w.arc,(9,209,0))
        feed(5,'R9:216')
        self.assertEqual(w.arc,(9,216,209))
        self.assertEqual(w.outbound[1],0)
        feed(9,'R10:230')
        self.assertEqual(w.arc[-1],0)
        feed(17,'R10:240')
        self.assertEqual(w.arc[-1],0)
        feed(21,'Rbad:234')
        self.assertIsNone(w.arc)

    def test_measured_left_is_chosen_only_with_an_exit(self):
        for veto in ('','lost','changed','short','pedestrian','police','precision','fork','unsupported'):
            with self.subTest(veto=veto):
                p,s=setup(22 if veto=='precision' else 37,speed=15)
                w=p.c.world
                w.outbound[1]=0
                p.c.token=48
                w.arc=(48,230,230)
                p.c.hits['wall']=(32-3.5j,1,.42)
                a=w.tracks['car']
                a.pos=25+0j
                a.velocity=3+0j
                if veto=='changed':p.c.token=49
                if veto=='lost':w.observed.clear()
                if veto=='short':w.arc=(48,125,125)
                if veto=='pedestrian':a.pedestrian=True
                if veto=='police':a.police=True
                if veto=='fork':p.c.road.junction[0]=38
                if veto=='unsupported':p.c.hits['other']=(34+3.55j,1,.42)
                o=p.plan(s,0,0,0,0)
                self.assertEqual(o.curve.goal>2.8,not veto)
