# SPDX-License-Identifier: MIT
"""Keep small curvature requests distinct from ordinary full corrections."""
import unittest
from pilot import street_trim

class StreetTrim(unittest.TestCase):
    def test_small_commands_are_mirrored(self):
        for v in (12,24,38):
            outputs=[street_trim(v,k,-.42) for k in (.0003,.001,.002,.003)]
            self.assertTrue(all(-.42<x<-.13 for x in outputs))
            self.assertEqual(outputs,sorted(outputs,reverse=True))
            self.assertAlmostEqual(street_trim(v,-.001,.42),-outputs[1])
            self.assertEqual(street_trim(v,0.,0.),0.)
    def test_low_speed_and_hard_turn_are_unmodified(self):
        for v,k in [(4.,.002),(7.,.005),(24.,.022),(32.,.04)]:
            self.assertEqual(street_trim(v,k,-.55),-.55)
