"""Replay cold owner timing into the real codec and disarmed pad session."""
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import engine
from scenarios import fixture
from test_lease_lifecycle import GAS, ZERO, Rig, tick


class ColdTrip(TestCase):
    def packets(self,timing):
        case=fixture(2,'clear')
        road,_=engine.select(case.scene.net,case.start,37)
        trip=engine.Trip(road,engine.Profile.parse('37','0','hoon','1'),None,
                         case.scene.net,None,None,sensor=Mock(token=1))
        start=replace(case.start,seq=2)
        received=[]
        clock=SimpleNamespace(now=0.,observer=0.)
        clock.monotonic=lambda:clock.now
        scan=Mock()
        class Wire(engine.Controller):
            def __enter__(self):
                self.generation=0
                self.sock=Mock()
                self.sock.sendall.side_effect=received.append
                return self
            def poll(self):
                self.generation=1
        schedule=iter(timing)
        def read(*,live):
            self.assertTrue(live)
            wall,dt,v=next(schedule)
            clock.now=(20+wall)/1000
            clock.observer+=dt/1000
            seq=len(received)+3
            scan.with_name.return_value.read_text.return_value=' '.join(map(str,[seq]+[100.]*32))
            s=replace(start,seq=seq,dt=dt/1000,t=clock.observer,vx=v,gear=3)
            return [*vars(s).values(),seq]
        # Exercise Trip.interrupt, Pilot.resense and actual packet selection
        # while the interrupted road batch is unavailable.
        with (patch.object(engine,'frame',return_value=start),patch.object(engine,'FRAME',scan),
              patch.object(engine,'read_frame',read),patch.object(engine,'time',clock),
              patch.object(engine,'requested',side_effect=lambda _:len(received)<len(timing)),
              patch.object(engine,'publish'),patch.object(type(trip.driver.c),'update',return_value=False)):
            self.assertEqual(engine.drive('test',start,trip,None,Wire),'hand')
        self.assertFalse(trip.abort)
        return received

    def test_measured_first_frame_lag_before_long_frames(self):
        # Synthetic slow frames after a delayed first decision.
        for tag,timing in (
            ('short',[(115,40,27.),(265,140,26.8),(430,190,26.7)]),
            ('long',[(110,40,26.),(360,120,25.7),(460,260,25.5),(590,130,25.4)])):
            with self.subTest(tag=tag):
                packets=self.packets(timing)
                self.assertEqual(packets[0].split()[2:],b'0 0 0.72 0 1'.split())
                events=[tick(20,2),tick(110,2,age=90,cmd=None)]
                for seq,((ms,dt,v),packet) in enumerate(zip(timing,packets,strict=True),3):
                    if seq>3:
                        self.assertEqual(packet.split()[2:],b'0 0 0 0 1 survey'.split())
                    events.append((*tick(ms+20,seq,dt=dt/1000,v=v)[:-1],packet))
                # First usable pair after 600 ms must be independent of the surveys.
                rig=Rig().run(*events,tick(700,seq+1,'1'),tick(744,seq+2,'1'))
                self.assertEqual(rig.output,[(20,GAS),(110,ZERO),(744,GAS)])
                self.assertEqual(rig.messages,[b'armed',b'reset 1'])

    def test_codec_refuses_survey_motion_or_parking(self):
        c=engine.Controller()
        c.sock=Mock()
        for values,park in ((GAS,False),((0,0,.72,0),False),(ZERO,True)):
            with self.assertRaises(ValueError):
                c.submit(4,.18,values,park,survey=True)
        c.sock.sendall.assert_not_called()

    def test_pad_rechecks_moving_and_fresh_pair(self):
        steps=[tick(20,2),tick(110,2,age=90,cmd=None)]
        for speed in (0,4):
            rig=Rig()
            with self.subTest(speed=speed),self.assertRaisesRegex(ValueError,'expired'):
                rig.run(*steps,tick(220,3,'1 survey',cmd=ZERO,v=20,dt=.11),
                        tick(350,4,'1 survey',cmd=ZERO,v=speed,dt=.13),tick(630,5,'1'))
            self.assertEqual(rig.output,[(20,GAS),(110,ZERO)])
        for cmd in (GAS,None):
            with self.subTest(cmd=cmd):
                rig=Rig().run(*steps,tick(160,3,'1'),tick(214,4,'1',dt=.12,cmd=cmd),
                              tick(240,5,'1'),tick(265,6,'1'))
                self.assertEqual(rig.output,[(20,GAS),(110,ZERO),(265,GAS)])
