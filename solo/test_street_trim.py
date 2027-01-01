# SPDX-License-Identifier: MIT
"""Disarmed Full Send correction tests. No devices or game inputs."""
from dataclasses import replace
from unittest import TestCase
from unittest.mock import patch

from pilot import street_trim
from style import Profile
from test_personality_turn import setup


def fixture(case='clear',side=1):
    speed=29 if case=='johnny' else 37
    p,s=setup(speed)
    if case!='unknown':
        Profile.parse(str(speed),'0','hoon','1').apply(p)
    s=replace(s,assist=0 if case=='stock' else 6,y=.16*side,air=int(case=='air'))
    p.steer=.19*side
    if case=='threat':p.planner.threats=[1]
    if case=='body':p.planner.best.reason='body'
    if case=='near':p.planner.best.room=25.
    if case=='pass':p.planner.flank_side=1
    if case=='reserve':p.planner.reservations[7]=object()
    if case=='hold':p.hold_station=40
    if case=='slide':p.slide.began=p.slide.released=s.t-.2
    if case=='brake':p.planner.best.limit=10.
    return p,s


class TestStreetTrim(TestCase):
    def test_only_small_curvatures(self):
        for d in (-1,1):
            for v,k in [(7,.003),(15,.022),(32,.04)]:
                self.assertEqual(street_trim(v,-k*d,.55*d),.55*d)
            self.assertAlmostEqual(street_trim(25,0,0),0.)
            self.assertTrue(.13<d*street_trim(25,-d*.0004,0.)<.17)
            self.assertTrue(.13<d*street_trim(25,-d*.003,.4*d)<.4)

    def test_ordinary_steering_no_pedal_edits(self):
        for side in (-1,1):
            for case in ('clear','brake'):
                p,s=fixture(case,side)
                new=p.control(s,s,())
                p,s=fixture(case,side)
                with patch('pilot.street_trim',side_effect=lambda v,k,raw:raw) as m:
                    old=p.control(s,s,())
                self.assertTrue(m.called)
                self.assertTrue(.13<side*new[0]<side*old[0])
                self.assertEqual(new[1:4],old[1:4])
                if case=='brake':self.assertGreater(new[2],.9)

    def test_preserve_sensitive_paths(self):
        for case in ('stock','unknown','johnny','threat','body','near','air',
                     'pass','reserve','hold','slide'):
            with self.subTest(case=case):
                p,s=fixture(case)
                with patch('pilot.street_trim',wraps=street_trim) as m:
                    p.control(s,s,())
                m.assert_not_called()
