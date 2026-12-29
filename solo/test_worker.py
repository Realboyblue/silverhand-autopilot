"""Isolated survey scheduling. No game or actuator access."""
from dataclasses import replace
import os
import unittest

from engine import ParkedWorker, search_area
from scenarios import fixture
from routes import select
from sensors import Sensor


class Worker(unittest.TestCase):
    def test_child_returns_same_road_and_survey_without_parent_objects(self):
        case=fixture(6,'clear')
        s=case.start
        net=case.scene.net
        road,expected=select(net,s,22)
        ports=[(road.p[j],road.f[j],j) for j in range(7,15)]
        args=(s,s,'rejoin',None,(ports,road.p[:17]),False,None,None,
              Sensor(case.scene,[],''))
        tile,steps=search_area(net,*args)
        self.assertTrue(steps)
        with ParkedWorker(net) as worker:
            self.assertNotEqual(os.getpid(),worker.submit(os.getpid).result(timeout=5))
            rebuilt,plan=worker.submit(select,net,s,22).result(timeout=5)
            self.assertEqual(expected,plan)
            self.assertEqual(road.p,rebuilt.p)
            observed,path=worker.submit(search_area,net,*args).result(timeout=5)
            self.assertEqual(steps,path)
            self.assertEqual(tile.cells,observed.cells)
            bad=replace(s,gz=s.gz+100)
            with self.assertRaises(ValueError):
                worker.submit(select,net,bad,22).result(timeout=5)
