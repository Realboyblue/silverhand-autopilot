"""Practice tightening follows release and yields to yaw and slip."""
from dataclasses import replace
from math import cos, sin
from unittest import TestCase

from test_powerslide import course
from powerslide import Sequence, Turn


class CompactTurn(TestCase):
    def test_mirrored_tightening_never_changes_the_powered_pulse(self):
        spec = Turn(180, 10.5, 12, .31, .79, .58, .28, .63, .44, .84)
        for side in (-1, 1):
            _, state = course(side)
            for hazard in ('none', 'yaw', 'slip', 'damage'):
                q = Sequence(spec, state, side)
                for i in range(8):
                    cmd = q.step(replace(state, t=state.t+i*.04), 0.)
                    self.assertEqual(cmd, (-side*.79, 1., 0, 1))
                s = replace(state, t=state.t+.32)
                if hazard == 'yaw':
                    q.rate = 2.66
                elif hazard == 'slip':
                    s = replace(s, vx=12*cos(.34), vy=-side*12*sin(.34))
                elif hazard == 'damage':
                    s = replace(s, hp=s.hp-1)
                steer, gas, brake, hand = q.step(s, 0.)
                self.assertFalse(hand)
                if hazard == 'damage':
                    self.assertTrue(q.abort)
                    self.assertEqual((steer, gas, brake), (0, 0, .65))
                else:
                    self.assertAlmostEqual(-side*steer, .84 if hazard == 'none' else .79)
                    self.assertEqual((gas, brake), (.28, 0))
