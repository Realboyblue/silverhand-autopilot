"""Replay cold owner timing into the real codec and disarmed pad session."""
from dataclasses import replace
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import engine
from scenarios import fixture
from test_lease_lifecycle import GAS, ZERO, Rig, tick


class ColdTrip(TestCase):
    def packets(self,timing,*,delay=None):
        case=fixture(2,'clear')
        road,_=engine.select(case.scene.net,case.start,37)
        trip=engine.Trip(road,engine.Profile.parse('37','0','hoon','1'),None,
                         case.scene.net,None,None,sensor=Mock(token=1))
        start=replace(case.start,seq=2)
        received=[]
        clock=SimpleNamespace(now=0.,observer=0.,last=2)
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
                clock.active=clock.last<2+len(timing)
        schedule=iter(enumerate(timing,3))
        tick_trip=trip.tick
        def compute(s,*args):
            result=tick_trip(s,*args)
            clock.now+=(delay or {}).get(s.seq,0)/1000
            clock.last=s.seq
            return result
        trip.tick=compute
        def read(*,live):
            self.assertTrue(live)
            seq,(wall,dt,v)=next(schedule)
            clock.now=(20+wall)/1000
            clock.observer+=dt/1000
            scan.with_name.return_value.read_text.return_value=' '.join(map(str,[seq]+[100.]*32))
            s=replace(start,seq=seq,dt=dt/1000,t=clock.observer,vx=v,gear=3)
            return [*vars(s).values(),seq]
        # Exercise Trip.interrupt, Pilot.resense and actual packet selection
        # while the interrupted road batch is unavailable.
        with (patch.object(engine,'frame',return_value=start),patch.object(engine,'FRAME',scan),
              patch.object(engine,'read_frame',read),patch.object(engine,'time',clock),
              patch.object(engine,'requested',side_effect=lambda _:clock.active),
              patch.object(engine,'publish'),patch.object(type(trip.driver.c),'update',return_value=False)):
            self.assertEqual(engine.drive('test',start,trip,None,Wire),'hand')
        self.assertFalse(trip.abort)
        return received

    def test_slow_observation_precedes_a_late_replan(self):
        # Hoon reroute. Rounded long frames, synthetic 50 ms planning stall.
        # The 600 ms lease expires before the third slow sample unless
        # the first pair of live, neutral observations reaches the pad.
        timing=[(120,63,17.),(343,178,17.8),(477,134,17.8),(613,136,17.7)]
        packets=self.packets(timing,delay={4:50})
        self.assertEqual([int(p.split()[0]) for p in packets],[3,4,5,6])
        events=[tick(20,2),tick(110,2,age=90,cmd=None)]
        for seq,((ms,dt,v),packet) in enumerate(zip(timing,packets,strict=True),3):
            if seq>3:
                self.assertEqual(packet.split()[2:],b'0 0 0 0 1 survey'.split())
                self.assertAlmostEqual(float(packet.split()[1]),(ms+20)/1000)
            events.append((*tick(ms+20,seq,dt=dt/1000,v=v)[:-1],packet))
        rig=Rig().run(*events,tick(711,7,'1'),tick(755,8,'1'))
        self.assertEqual(rig.output,[(20,GAS),(110,ZERO),(755,GAS)])
        for veto in ('host','game','request','controller','cancel'):
            rig=Rig()
            with self.subTest(veto=veto),self.assertRaises(ValueError):
                rig.run(*events,tick(711,7,'1',manual=veto),tick(755,8,'1'))
            self.assertEqual(rig.output,[(20,GAS),(110,ZERO)])

    def test_no_early_receipt_for_a_changed_or_stopping_trip(self):
        case=fixture(2,'clear')
        road,_=engine.select(case.scene.net,case.start,37)
        trip=engine.Trip(road,engine.Profile.parse('37','0','hoon','1'),None,
                         case.scene.net,None,None,sensor=Mock(token=1))
        prior=replace(case.start,seq=9)
        s=replace(prior,seq=10,vx=18,dt=.18)
        self.assertFalse(trip.can_survey(s))
        trip.last_pose=prior
        self.assertTrue(trip.can_survey(s))
        for changes in (dict(seq=11),dict(hp=prior.hp-1),dict(vx=-12)):
            self.assertFalse(trip.can_survey(replace(s,**changes)))
        for attr in ('abort','arrest','entry','surveying','pending','lift','hill_hold','physical_stop'):
            with patch.object(trip,attr,True):
                self.assertFalse(trip.can_survey(s),attr)
        with patch.object(trip.driver,'retreat',True):
            self.assertFalse(trip.can_survey(s))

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

    def test_long_short_long_hitches_confirm_ownership_but_not_motion(self):
        # A game frame can be much shorter than its wall interval. Model
        # two long frames around one live 71 ms rebuild, then clear scans.
        timing=[(320,316,19.),(400,71,19.),(582,157,19.)]
        packets=self.packets(timing)
        self.assertEqual(len(packets),3)
        self.assertEqual([p.endswith(b'survey') for p in packets],[True,False,True])
        events=[tick(20,2),tick(110,2,age=90,cmd=None)]
        for seq,((ms,dt,v),packet) in enumerate(zip(timing,packets,strict=True),3):
            events.append((*tick(ms+20,seq,dt=dt/1000,v=v)[:-1],packet))
        # Long frame discards the short decision. Two more must follow.
        rig=Rig().run(*events,tick(646,6,'1'),tick(694,7,'1'))
        self.assertEqual(rig.output,[(20,GAS),(110,ZERO),(694,GAS)])
        for step in (3,4,5):
            rig=Rig()
            with self.assertRaises(ValueError):
                rig.run(*events[:step],tick(events[step-1][0]+10,step+1,'1',manual='request'))
            self.assertEqual(rig.output,[(20,GAS),(110,ZERO)])

    def test_invalid_middle_frame_cannot_renew_the_survey(self):
        for kwargs in (dict(air=1),dict(v=2),dict(delay=30),dict(command_seq=4,seq=5),
                       dict(cmd=GAS),dict(cmd=ZERO),dict(seq=5)):
            rig=Rig()
            args=dict(seq=4,v=19,dt=.071,cmd=(0,0,.72,0))
            args.update(kwargs)
            with self.subTest(args=args),self.assertRaisesRegex(ValueError,'expired'):
                rig.run(tick(20,2),tick(110,2,age=90,cmd=None),
                        tick(340,3,'1 survey',cmd=ZERO,v=19,dt=.316),
                        tick(420,suffix='1',**args),tick(625,6,'1'))
            self.assertEqual(rig.output,[(20,GAS),(110,ZERO)])
