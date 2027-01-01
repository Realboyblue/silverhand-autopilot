"""Exercise the real trip lease and frame parser, with no display or input device."""
import os
import socket
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

import engine  # installs the portable driver imports
import pad
import transport


GAS = (0, .6, 0, 0)
HOLD = (0, 0, 0, 1)
ZERO = (0, 0, 0, 0)
GOAL = (100, 0, 7)
CLEAR = (0, 0, 0)


class CameraBinding(unittest.TestCase):
    def test_only_vehicle_camera_can_exempt_q(self):
        import json
        with TemporaryDirectory() as d:
            file=Path(d)/'settings.json'
            self.assertFalse(pad.camera_only(file))
            file.write_text('{')
            self.assertFalse(pad.camera_only(file))
            for camera,turn,ok in [('IK_Q','IK_A',True),('IK_Q','IK_Q',False),
                                  ('IK_C','IK_Q',False),('IK_C','IK_A',False)]:
                options=[dict(name='vehicleToggleCam',value=camera),
                         dict(name='vehicleSteerLeft',value=turn)]
                file.write_text(json.dumps(dict(data=[dict(
                    group_name='/key_bindings/SettingsVehicle', options=options)])))
                self.assertEqual(pad.camera_only(file),ok)


def frame(seq, *, epoch=1, car='car', pin=GOAL, x=99, z=7.42, v=0, dt=.03, air=0):
    return ' '.join(map(str, (seq,epoch,car,seq/30,dt,x,0,z,v,0,0,1,0,0,100,0,0,1,1,air,1800,*pin,seq)))


def tick(ms, seq, suffix='', *, cmd=GAS, age=0, delay=0, raw=None, manual=None,
         command_seq=None, **pose):
    """At ms, a received command (or timeout) coincides with an observer update."""
    if cmd is not None:
        command = (command_seq if command_seq is not None else seq, (ms-delay)/1000, *cmd, suffix)
        cmd = ' '.join(map(str, command)).strip().encode()
    return ms, frame(seq, **pose) if raw is None else raw, age, manual, cmd


class Rig:
    """Real packet boundaries, a private observer file and a deterministic clock."""
    def __init__(self):
        self.ms = 0
        self.messages = []
        self.output = []
        self.veto = None

    def run(self, *steps, initial=None, token='trip'):
        clock = SimpleNamespace(monotonic=lambda: self.ms/1000,
                                time=lambda: 10000+self.ms/1000, sleep=lambda _: None)
        steps = iter(steps)
        server, client = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with TemporaryDirectory() as tmp, server, client:
            root = Path(tmp)
            current = root/'frame'
            current.write_text(initial or frame(1))
            os.utime(current, (10000, 10000))
            request = root/'request'
            request.write_text(f'{token} 1 1 car 37 0 1 1 100 0 7 {token}')
            (root/'end').write_text('20000')
            (root/'js0').touch()

            def local(path):
                return root/Path(path).name if path != '/sys/class/input' else root

            def send(data):
                n = server.send(data)
                self.messages.append(client.recv(128))
                return n

            def receive(size):
                step = next(steps, None)
                if step is None:
                    return b''
                self.ms, text, age, self.veto, packet = step
                current.write_text(text)
                stamp = clock.time()-age/1000
                os.utime(current, (stamp, stamp))
                if self.veto == 'request':
                    request.write_bytes(b'OFF')
                if self.veto == 'controller':
                    (root/'js1').touch()
                if self.veto == 'cancel':
                    (root/'cancel').touch()
                if packet is None:
                    raise socket.timeout
                client.sendall(packet)
                return server.recv(size)

            def check(window):
                if self.veto == window:
                    raise ValueError('manual')

            def emit(*values):
                self.output.append((self.ms, values or ZERO))

            display = SimpleNamespace(check=check)
            wire = SimpleNamespace(send=send, recv=receive, settimeout=server.settimeout)
            with (patch.object(pad,'Path',local), patch.object(pad,'FRAME',current),
                  patch.object(transport,'FRAME',current), patch.object(pad,'time',clock),
                  patch.object(transport,'time',clock)):
                pad.session(wire, SimpleNamespace(emit=emit), display, display, 'host','game',trip=True)
        return self


class LeaseLifecycle(unittest.TestCase):
    def test_moving_arm_requires_explicit_forward_roll(self):
        rig=Rig().run(tick(30,2,'0',v=11),initial=frame(1,v=11),token='trip-roll')
        self.assertEqual(rig.messages,[b'armed'])
        self.assertEqual(rig.output,[(30,GAS)])
        with self.assertRaisesRegex(ValueError,'park first'):
            Rig().run(initial=frame(1,v=11))
        for pose in (dict(v=-11),dict(air=1),dict(dt=.12),dict(pin=CLEAR),dict(car='other')):
            rig=Rig()
            with self.subTest(pose=pose),self.assertRaises(ValueError):
                rig.run(initial=frame(1,**pose),token='trip-roll')
            self.assertEqual(rig.messages,[])
        rig=Rig()
        with self.assertRaisesRegex(ValueError,'manual'):
            rig.run(tick(30,2,'0',v=11,manual='host'),initial=frame(1,v=11),token='trip-roll')
        self.assertFalse(rig.output)

    def test_live_slow_frames_keep_trip_only(self):
        # Irregular fresh observations cross two motion expiry windows.
        times=(135,185,165,140,270,370)
        events=[tick(20,2),tick(110,2,age=90,cmd=None)]
        ms=20
        for seq,dt in enumerate(times,3):
            ms+=dt
            events.append(tick(ms,seq,'1 survey',cmd=ZERO,v=26,dt=dt/1000))
        rig=Rig().run(*events,tick(ms+35,9,'1'),tick(ms+72,10,'1'))
        self.assertEqual(rig.output,[(20,GAS),(110,ZERO),(ms+72,GAS)])
        self.assertEqual(rig.messages,[b'armed',b'reset 1'])
        for veto in ('host','game','request','controller','cancel'):
            rig=Rig()
            with self.subTest(veto=veto),self.assertRaises(ValueError):
                rig.run(*events,tick(ms+25,9,'1',manual=veto),tick(ms+60,10,'1'))
            self.assertEqual(rig.output,[(20,GAS),(110,ZERO)])

    def test_survey_never_grants_motion_or_unbounded_renewal(self):
        start=[tick(20,2),tick(110,2,age=90,cmd=None)]
        def observe(ms,seq,gen=1,**kw):
            return tick(ms,seq,f'{gen} survey',cmd=ZERO,v=20,dt=.16,**kw)
        for trial in ([observe(200,3),tick(621,4,'1')],
                      [observe(210,3),observe(370,4),tick(971,5,'1')],
                      [observe(200,3),observe(380,4,delay=30),tick(621,5,'1')],
                      [observe(200,3),observe(380,4,0),tick(621,5,'1')],
                      [observe(200,3),observe(380,5),tick(621,6,'1')],
                      [tick(200,3,'1 survey',dt=.16)],
                      [observe(200,3),observe(380,4,pin=(12,13,14))],
                      [observe(200,3),observe(380,4,car='other')],
                      [observe(200,3),observe(380,4,epoch=2)],
                      [observe(200,3),observe(380,4),tick(510,5,'1',dt=.6)],
                      [observe(160*i,i+2) for i in range(1,14)]):
            rig=Rig()
            with self.subTest(trial=trial[-1]),self.assertRaises(ValueError):
                rig.run(*start,*trial)
            self.assertEqual(rig.output,[(20,GAS),(110,ZERO)])

    def test_hitch_neutral_then_only_new_decisions(self):
        rig = Rig().run(tick(20,2), tick(110,2,age=90,cmd=None),
                        tick(360,2,age=340,cmd=None), tick(415,3,'0'),
                        tick(450,4,'1'), tick(482,5,'1'))
        self.assertEqual(rig.messages, [b'armed', b'reset 1'])
        self.assertEqual(rig.output, [(20,GAS), (110,ZERO), (482,GAS)])

    def test_terminal_marker_loss_over_three_seconds(self):
        rig = Rig().run(tick(20,2,pin=CLEAR,v=4),
                        *(tick(i*40,i+2,cmd=HOLD,pin=CLEAR) for i in range(1,101)),
                        tick(4040,103,'0 park',cmd=ZERO,pin=CLEAR))
        self.assertIn((20,(0,0,.72,0)),rig.output)
        self.assertIn((4000,HOLD),rig.output)
        self.assertEqual(rig.output[-1],(4040,ZERO))
        self.assertEqual(rig.messages,[b'armed',b'park 103'])

    def test_all_reset_sources_invalidate_queued_packets(self):
        sources = [
            tick(42,3,raw=''),
            tick(42,3,age=95),
            tick(90,3,delay=60),
            tick(120,3,cmd=None),
        ]
        for source in sources:
            with self.subTest(source=source):
                rig = Rig().run(tick(20,2),source,
                                tick(145,4), tick(165,5,'0'),
                                tick(190,6,'1'),tick(220,7,'1'))
                self.assertEqual(rig.messages,[b'armed',b'reset 1'])
                self.assertEqual(rig.output,[(20,GAS),(source[0],ZERO),(220,GAS)])

    def test_second_hitch_needs_a_new_generation(self):
        rig = Rig().run(tick(10,2),tick(110,3,cmd=None),
                        tick(135,4,'1'),tick(165,5,'1'),
                        tick(268,6,cmd=None),tick(285,7,'1'),
                        tick(305,8,'2'),tick(330,9,'2'))
        self.assertEqual(rig.messages,[b'armed',b'reset 1',b'reset 2'])
        self.assertEqual(rig.output,[(10,GAS),(110,ZERO),(165,GAS),
                                     (268,ZERO),(330,GAS)])

    def test_neutral_does_not_renew_expiry(self):
        for last in (tick(601,5,'1'),tick(225,5,'1',dt=.60)):
            rig = Rig()
            with self.subTest(last=last),self.assertRaises(ValueError):
                rig.run(tick(100,2,cmd=None),tick(160,3,'0'),
                        tick(210,4,'1'), last)
            self.assertEqual(rig.output,[(100,ZERO)])

    def test_fresh_pair_requires_matching_frame_and_timestamp(self):
        for spoiled in (tick(162,5,'1',delay=30), tick(162,5,'1',command_seq=4)):
            with self.subTest(spoiled=spoiled):
                rig = Rig().run(tick(100,2,cmd=None),tick(130,3,'1'),
                                spoiled,tick(195,6,'1'),tick(225,7,'1'))
                self.assertEqual(rig.output,[(100,ZERO),(225,GAS)])
        # Two valid decisions too far apart cannot prove fresh control.
        rig = Rig().run(tick(100,2,cmd=None),tick(130,3,'1'),
                        tick(235,4,'1'),tick(260,5,'1'))
        self.assertEqual(rig.output,[(100,ZERO),(260,GAS)])

    def test_manual_and_focus_veto_during_each_stage(self):
        normal = [tick(20,2)]
        hitch = normal + [tick(120,2,cmd=None,age=100)]
        fresh = hitch + [tick(155,3,'1')]
        resumed = fresh + [tick(180,4,'1')]
        terminal = normal + [tick(50,3,pin=CLEAR,cmd=HOLD)]
        parked = terminal + [tick(80,4,'0 park',pin=CLEAR,cmd=ZERO)]
        for stage,steps in [('launch',[]),('driving',normal),('neutral',hitch),
                            ('first new frame',fresh),('resumed',resumed),
                            ('terminal',terminal),('parked',parked)]:
            for veto in ('host','game','request','cancel','controller'):
                with self.subTest(stage=stage,veto=veto):
                    rig = Rig()
                    ms = (steps[-1][0] if steps else 0)+25
                    proof = stage in ('terminal','parked')
                    event = tick(ms,6,'0 park' if proof else '1' if len(steps)>=2 else '',
                                 pin=CLEAR if proof else GOAL,
                                 cmd=ZERO if proof else GAS,manual=veto)
                    with self.assertRaisesRegex(ValueError,
                            {'host':'manual','game':'manual','request':'trip ended',
                             'cancel':'lab stop','controller':'other controller'}[veto]):
                        rig.run(*steps,event)
                    self.assertFalse(any(t==ms and values!=ZERO for t,values in rig.output))
                    self.assertNotIn(b'park 6',rig.messages)

    def test_owner_and_destination_changes_revoke_even_while_neutral(self):
        for changed in [dict(epoch=2),dict(car='taxi'),dict(pin=(100,0,9)),
                        dict(pin=CLEAR,x=20),dict(pin=CLEAR,v=9),dict(raw='OFF 2')]:
            with self.subTest(changed=changed):
                rig = Rig()
                with self.assertRaises(ValueError):
                    rig.run(tick(10,2),tick(110,2,cmd=None),tick(125,3,'1'),
                            tick(148,4,'1',**changed))
                self.assertEqual(rig.output,[(10,GAS),(110,ZERO)])

    def test_disappearance_never_returns_to_power(self):
        rig = Rig()
        with self.assertRaises(ValueError):
            rig.run(tick(20,2,pin=CLEAR),tick(55,3,pin=CLEAR),tick(85,4))
        self.assertTrue(any(values==HOLD for _,values in rig.output))
        self.assertTrue(all(values in (HOLD,ZERO) for _,values in rig.output))

    def test_parking_proof_must_be_neutral_fresh_and_within_gate(self):
        for invalid in (dict(v=.051),dict(x=95.99),dict(z=9.01),dict(air=1),
                        dict(cmd=HOLD),dict(cmd=GAS),dict(command_seq=3),dict(delay=30)):
            with self.subTest(invalid=invalid):
                rig = Rig()
                try:
                    rig.run(tick(15,2,pin=CLEAR,cmd=HOLD),
                            tick(45,4,'0 park',pin=CLEAR,**{'cmd':ZERO,**invalid}))
                except ValueError:
                    pass  # Either a brake-only command or a revoked lease is safe.
                self.assertFalse(any(msg.startswith(b'park') for msg in rig.messages))
                self.assertTrue(all(v in (HOLD,ZERO) for _,v in rig.output))

    def test_authority_cannot_cross_reset_during_cleared_pin_stop(self):
        rig = Rig().run(tick(20,2,cmd=HOLD,pin=CLEAR),
                        tick(130,2,age=110,cmd=None,pin=CLEAR),
                        tick(160,3,'0 park',cmd=ZERO,pin=CLEAR),
                        tick(185,4,'1 park',cmd=ZERO,pin=CLEAR),
                        tick(210,5,'1 park',cmd=ZERO,pin=CLEAR))
        self.assertEqual(rig.messages,[b'armed',b'reset 1',b'park 5'])
        self.assertTrue(all(v in (HOLD,ZERO) for _,v in rig.output))

    def test_forged_generation_duplicate_and_malformed_commands(self):
        for invalid in (tick(45,3,'1'),tick(45,2),tick(45,3,'0 stop'),
                        tick(45,3,cmd=(.1,.4,.3,0)),tick(45,3,dt=float('nan'))):
            with self.subTest(invalid=invalid):
                rig = Rig()
                with self.assertRaises(ValueError):
                    rig.run(tick(20,2),invalid)
                self.assertEqual(rig.output,[(20,GAS)])

    def test_controller_echoes_reset_and_demands_own_park_ack(self):
        server, client = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with server, client:
            server.settimeout(.1)
            # Replace only the connection, retaining the production codec.
            driver = engine.Controller()
            driver.sock, driver.generation = client, 0
            server.sendall(b'reset 1')
            self.assertFalse(driver.poll())
            self.assertTrue(driver.submit(3,.12,GAS))
            self.assertEqual(server.recv(128).split(),b'3 0.12 0 0.6 0 0 1'.split())
            server.sendall(b'park 3')
            self.assertFalse(driver.submit(4,.15,ZERO,park=True))
            self.assertEqual(server.recv(128).split(),b'4 0.15 0 0 0 0 1 park'.split())
            server.sendall(b'park 5')
            self.assertTrue(driver.submit(5,.18,ZERO,park=True))
            server.sendall(b'reset 3')
            with self.assertRaises(ValueError):
                driver.poll()


class RecoveryRoad(unittest.TestCase):
    def test_af02_interval_rebuilds_local_plan(self):
        from rollout import run
        from scenarios import fixture
        for name in ('hitch164','hitch270','hitch','hitch600'):
            with self.subTest(name=name):
                trace=[]
                result=run(fixture(3,name),'johnny',trace=trace)
                if name=='hitch600':
                    self.assertEqual(result['reason'],'observer expired')
                    self.assertFalse(result['arrived'])
                    continue
                self.assertTrue(result['arrived'] and result['completed'])
                self.assertEqual(trace[65][5:9],ZERO)
                self.assertTrue(all(row[-1]=='resense' and not row[5] and not row[6]
                                    for row in trace[65:69]))
                self.assertTrue(any(row[6]>0 for row in trace[70:]))
