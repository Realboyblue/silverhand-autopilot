"""Timing is opt-in, lossy and carries no actuator authority."""
import os
import socket
import tempfile
import unittest
from unittest.mock import patch
from transport import timing_sink


class Timing(unittest.TestCase):
    def test_no_listener_and_full_queue_cannot_block(self):
        with tempfile.TemporaryDirectory() as d:
            path=d+'/timing'
            with patch.dict(os.environ,SILVERHAND_TIMING=path):
                self.assertIsNone(timing_sink())
                with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as rx:
                    rx.bind(path)
                    trace=timing_sink()
                    trace("event",7)
                    rx.settimeout(.1)
                    self.assertEqual(rx.recv(256).split()[1:],[b'event',b'7'])
                    for i in range(128):
                        trace("drop",i)
                trace("closed")

    def test_standby_only_accepts_its_own_kernel_device(self):
        from pathlib import Path
        from types import SimpleNamespace
        import pad
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            js=root/'js0'
            js.mkdir()
            (root/'input7').mkdir()
            (js/'device').symlink_to(root/'input7')
            device=SimpleNamespace(fd=42)
            with patch.object(pad,'Path',return_value=root), patch.object(pad.fcntl,'ioctl') as query:
                query.return_value=b'input7\0'
                self.assertTrue(pad.sole_pad(device))
                query.assert_called_once_with(42,0x8040552c,bytes(64))
                query.return_value=b'input8\0'
                (root/'input8').mkdir()
                self.assertFalse(pad.sole_pad(device))
                query.return_value=b'input7\0'
                (root/'js1').mkdir()
                self.assertFalse(pad.sole_pad(device))
                with self.assertRaises(ValueError):
                    pad.standby()

    def test_pointer_is_not_a_controller_and_js1_must_belong_to_our_fd(self):
        from pathlib import Path
        from types import SimpleNamespace
        import pad
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            mouse=root/'js0/device'
            mouse.mkdir(parents=True)
            (mouse/'name').write_text('libvirtualhid Mouse (Absolute)')
            (mouse/'modalias').write_text('input:b0003v1209p0003e0001-e0,1,3,k110,111,112,113,114,ra0,1,mlsfw')
            with patch.object(pad,'Path',return_value=root),patch.object(pad.fcntl,'ioctl',return_value=b'input7'):
                self.assertFalse(pad.controllers())
                (root/'input7').mkdir()
                (root/'js1').mkdir()
                (root/'js1/device').symlink_to(root/'input7')
                self.assertTrue(pad.sole_pad(SimpleNamespace(fd=42)))
                (mouse/'modalias').write_text('input:b0003v1209p0003e0001-e0,1,3,k130,131,ra0,1,mlsfw')
                self.assertFalse(pad.sole_pad(SimpleNamespace(fd=42)))

    def test_room_reserves_braking_under_boost(self):
        from pilot import power_room
        from types import SimpleNamespace
        s=SimpleNamespace(assist=4,air=False,gear=5,gas=1,brake=0,planar=35,dt=.035,fz=0)
        self.assertTrue(power_room(s,50,220,.27,6))
        self.assertFalse(power_room(s,50,155,.27,6))
        self.assertFalse(power_room(s,38,220,.27,6))
        for k,v in [('assist',0),('air',True),('gas',.9),('brake',.1),('dt',.07),('gear',2)]:
            self.assertFalse(power_room(SimpleNamespace(**{**vars(s),k:v}),50,220,.27,6))

    def test_chassis_thrust_reserves_full_impulse(self):
        from pilot import power_room
        from types import SimpleNamespace
        s=SimpleNamespace(assist=5,air=False,gear=1,gas=1,brake=0,planar=9,dt=.035,fz=0)
        self.assertTrue(power_room(s,30,64,.27,6))
        self.assertFalse(power_room(s,30,30,.27,6))
        self.assertFalse(power_room(s,14,64,.27,6))
        s.brake=.01
        self.assertFalse(power_room(s,30,64,.27,6))

    def test_rear_return_and_visible_goal(self):
        from pilot import power_corridor
        def room(q,reason='range'):
            hits={1:(q,1,0)}
            result=power_corridor(hits,10j,-1j,reason,227,251)
            self.assertIn(1,hits)
            return result
        self.assertEqual(room(16j,'goal'),227)
        self.assertEqual(room(15j),0)
        self.assertEqual(room(-12j),0)
        self.assertEqual(room(20j,'body'),0)

    def test_slow_frame_reassesses_the_line_before_deferring_alternatives(self):
        from lattice import defer_alternatives
        from types import SimpleNamespace as Record
        curve=Record(goal=1.6,rejoin=False)
        old=Record(curve=curve)
        opt=Record(curve=curve,reason='range',limit=46,cost=1,exposure=0,graze_m=0,room=203)
        def eligible(dt=.072,**change):
            return defer_alternatives(Record(dt=dt,planar=35,air=False),
                Record(**{**vars(opt),**change}),old,.27,6,5)
        self.assertTrue(eligible())
        for args in [dict(dt=.03),dict(dt=.085),dict(room=120),dict(reason='body'),
                     dict(graze_m=.1),dict(limit=34),dict(curve=Record(goal=1.6,rejoin=False))]:
            self.assertFalse(eligible(**args))

    def test_slow_braking_only_defers_optional_pass_after_fresh_sweep(self):
        from types import SimpleNamespace as Record
        from lattice import Curve, Option, defer_pass
        curve=Curve(0,-1.7,0,-1.6,30,7)
        old=Option(curve,68,26,1,'body',.6,12)
        opt=Option(curve,66,25,1,'body',.6,12)
        s=Record(seq=21,t=2.,dt=.072,air=False,planar=27,brake=.3,gas=0,x=0,y=0)
        car=Record(ordinary_car=True,pedestrian=False,police=False,pursuing=False,
                   heading=1,velocity=.3,pos=73+1j,stamp=1.88)
        w=Record(tracks={1:car},observed={1},stamp=1.88,seq=19)
        road=Record(k=[.0001]*180,f=[1]*180,end=179)
        def eligible():
            return defer_pass(s,opt,old,w,2,road)
        self.assertTrue(eligible())
        for obj,field,value in [(s,'dt',.085),(s,'dt',.045),(s,'air',True),
                (s,'brake',0),(s,'gas',.2),(opt,'limit',28),(opt,'room',47),
                (opt,'curve',Curve(0,-1.7,0,-1.6,30,7)),(opt,'reason','edge'),
                (opt,'graze_m',.1),(old,'reason','range'),(car,'pedestrian',True),
                (car,'police',True),(car,'velocity',-9),(car,'pos',25),
                (w,'observed',set()),(w,'tracks',{1:car,2:car}),(w,'seq',10),
                (car,'stamp',1.85),(road,'k',[.05]*180)]:
            with self.subTest(field=field),patch.object(obj,field,value):
                self.assertFalse(eligible())
