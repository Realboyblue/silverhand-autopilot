"""Check low-speed, previously braking arcs without weakening pulse vetoes."""
from dataclasses import replace
from unittest import TestCase

from test_slide import Slide, corner, prepared, run


class ArcPickup(TestCase):
    def test_slow_pickup_requires_established_clear_turn_and_power_demand(self):
        for case in ('ok', 'yaw', 'heading', 'speed', 'damage', 'actor', 'pedal',
                     'light', 'narrow', 'stale', 'edge', 'hold', 'johnny'):
            p, s = prepared()
            p.slide = Slide()
            s = replace(s, vx=12.4)
            pedals = (.35, 0, 0)
            heading = 0.
            if case == 'yaw': p.yaw = .23
            if case == 'heading': heading = .08
            if case == 'speed': s = replace(s, vx=11.8)
            if case == 'damage': s = replace(s, hp=21)
            if case == 'actor': p.c.world.tracks[1] = object()
            if case == 'pedal': pedals = (0, .1, 0)
            if case == 'light': pedals = (.15, 0, 0)
            if case == 'narrow': p.planner.best.width = 8.75
            if case == 'stale': p.c.world.stamp = .7
            if case == 'edge': p.c.rows[49].ground[2] = (-999, 0.)
            if case == 'hold': p.hold_station = 90
            if case == 'johnny': p.profile = replace(p.profile, cruise=29)
            actual = p.slide.command(p, s, .01, heading, 0., .031, 71., pedals)
            self.assertEqual(actual, ((0, 0, 1), True) if case == 'ok' else (pedals, False), case)
            self.assertIsNone(p.slide.power_seq)

    def test_mirrored_open_arcs_recover_under_normal_planner(self):
        for side in (-1, 1):
            trace = []
            result = run(corner(r=24, sign=side, runout=60), 'full', trace=trace, hoon=True)
            self.assertTrue(result['arrived'])
            self.assertFalse(result['collision'])
            pulse = [i for i, row in enumerate(trace) if row[8] and row[4] > 8]
            self.assertGreater(len(pulse), 5)
            self.assertLess(trace[pulse[0]][4], 13)
            self.assertTrue(all(trace[i][6:9] == (0, 0, 1) for i in pulse))
            self.assertGreater(max(r[4] for r in trace[pulse[-1]:]), trace[pulse[0]][4])
