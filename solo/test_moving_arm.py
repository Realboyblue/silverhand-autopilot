"""Moving handoff with the live road protocol and no physical devices."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import engine
import corridor
from network import reference
from pilot import Pilot
from test_lease_lifecycle import frame


class RollingStart(unittest.TestCase):
    def setUp(self):
        self.road=reference([(0j,0,1),(240+0j,0,1)],240+0j,37)
        self.pilot=Pilot(self.road,self.road.end,37)
        self.first=engine.state(self.raw(30))
        self.now=engine.state(self.raw(56))

    def raw(self,seq):
        return frame(seq,x=.5*(seq-30),z=.42,v=15,pin=(240,0,0)).split()

    def test_rebase_between_tap_and_arm(self):
        self.assertEqual(engine.rolling_position(self.first,self.now,self.pilot),13)
        for changes in (dict(seq=29),dict(t=4),dict(hp=80),dict(z=5),dict(y=-4),
                        dict(x=55),dict(air=1),dict(vx=-5),dict(vy=4),dict(fx=-1),
                        dict(gx=241),dict(car='new'),dict(epoch='new'),dict(dt=.2)):
            with self.subTest(changes=changes), self.assertRaises(engine.MovingStart):
                engine.rolling_position(self.first,replace(self.now,**changes),self.pilot)
        self.pilot.end=20
        with self.assertRaises(engine.MovingStart):
            engine.rolling_position(self.first,self.now,self.pilot)

    def test_survey_before_control(self):
        req='ride-roll 1 30 car 37 0 1 1 240 0 0 ride-roll'.split()
        with TemporaryDirectory() as tmp:
            here=Path(tmp)
            request=here/'request'
            request.write_text(' '.join(req))
            def read(live):
                self.assertTrue(live)
                if (here/'look').exists():
                    tag=abs(int((here/'look').read_text().split()[2]))
                    row=[1,56,tag,16,56/30,*([0,0]*9),57,tag]
                    (here/'road').write_text(' '.join(map(str,row)))
                    return self.raw(57)
                return self.raw(56)
            with (patch.object(engine,'FRAME',here/'frame'),
                  patch.object(corridor,'FRAME',here/'frame'),
                  patch.object(engine,'REQUEST',request),
                  patch.object(engine,'read_frame',read),
                  patch.object(engine,'frame',side_effect=[self.first,self.now]),
                  patch.object(engine,'select',return_value=(self.road,dict(miss=0))),
                  patch.object(engine,'ParkedWorker'),patch.object(engine,'drive') as drive):
                engine.execute(None,req,None)
                self.assertIn(16,drive.call_args.args[2].driver.c.rows)
                request.write_text('OFF')
                self.assertFalse(engine.observe_start(req,self.first,self.pilot))
