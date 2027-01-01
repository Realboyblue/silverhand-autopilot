"""Full Send turn-in, release and guarded return to grip. No live I/O."""
from dataclasses import replace
from unittest import TestCase

from style import Profile
from test_slide import Case, Scene, Network, start, _arc, _strip, run, prepared, Slide


def setup(side, hoon):
    p, s = prepared()
    p.slide = Slide()
    p.road.end = p.end
    p.profile = Profile.parse('37', '0', 'hoon' if hoon else '1', '1')
    p.steer, p.yaw = -.58*side, .34*side
    p.planner.lag, p.planner.brake = .27, 6.
    p.planner.best.curve.rejoin = False
    p.road.p = [complex(j-p.i, 0) for j in range(141)]
    p.road.k = [0.]*141
    p.road.k[40:65] = [side*.038]*25
    p.road.junction[34:66] = [0]*32
    p.c.hits = {1: (12+18j, s.t, 1.)}
    s = replace(s, mass=1800 if hoon else 1450, assist=5)
    return p, s


def command(p, s, pedals=(.82, 0, 0), slip=.014):
    return p.slide.command(p, s, slip, .01, 0., .03*(1 if p.yaw > 0 else -1), 77., pedals)


class ConnectorSlide(TestCase):
    def test_pulse_then_planner_power_without_trigger_overlap(self):
        for side in (-1, 1):
            for hoon in (True, False):
                p, s = setup(side, hoon)
                pulses = []
                gas = []
                for j in range(36):
                    a = replace(s, seq=s.seq+j, t=s.t+j*.034)
                    p.c.world.seq, p.c.world.stamp = a.seq, a.t
                    p.plan_time = a.t
                    for row in p.c.rows.values():
                        row.stamp = a.t
                    (g, brake, hand), pulse = command(p, a)
                    self.assertEqual(hand, pulse)
                    self.assertFalse(brake or (g and hand))
                    self.assertIsNone(p.slide.power_seq)
                    self.assertLessEqual(g, .82)
                    if pulse:
                        self.assertGreater(-p.steer*side, .58)
                        pulses.append(j)
                    gas.append(g)
                self.assertIn(len(pulses), range(6, 11))
                self.assertEqual(pulses, list(range(len(pulses))))
                self.assertEqual(gas[len(pulses)], 0)
                self.assertEqual(gas[-1], .82)
                self.assertIsNotNone(p.slide.exit)

    def test_whole_arc_and_each_fresh_frame_must_be_clear(self):
        for defect in ('actor', 'return', 'hold', 'split', 'brake', 'gap', 'stale', 'tyre',
                       'transient', 'veto', 'grade', 'height', 'authority'):
            for active in (False, True):
                p, s = setup(1, False)
                if active:
                    self.assertTrue(command(p, s)[1])
                    s = replace(s, seq=s.seq+1, t=s.t+.035)
                pedals = (.6, 0, 0)
                if defect == 'actor': p.c.world.tracks[1] = object()
                if defect == 'return': p.c.hits[2] = (18+1j, s.t, 1.)
                if defect == 'hold': p.hold_station = 80
                if defect == 'split': p.road.split[0] = [19]*141
                if defect == 'brake': pedals = (0, .75, 0)
                if defect == 'gap': p.c.world.gaps[-1] = 0
                if defect == 'stale': p.c.world.stamp = .4
                if defect == 'tyre': p.c.rows[49].ground[2] = (-999, 0.)
                if defect == 'transient': p.c.transient = [object()]
                if defect == 'veto': s = replace(s, air=1)
                if defect == 'grade': s = replace(s, fz=.06)
                if defect == 'height': p.road.deck[49] = 2.
                if defect == 'authority': s = replace(s, dt=.086)
                self.assertEqual(command(p, s, pedals), (pedals, False), (defect, active))

    def test_no_cross_profile_or_approach_activation(self):
        for veto in ('johnny', 'precision', 'bike', 'disabled', 'approach', 'reverse', 'second'):
            p, s = setup(1, False)
            if veto == 'johnny': p.profile = replace(p.profile, cruise=29)
            if veto == 'precision': p.profile = replace(p.profile, cruise=22)
            if veto == 'bike': p.profile = replace(p.profile, bike=True)
            if veto == 'disabled': p.profile = replace(p.profile, slide=False)
            if veto == 'approach': p.road.junction[40] = 1
            if veto == 'reverse': s = replace(s, gear=0)
            if veto == 'second': p.road.k[64] = -.04
            self.assertFalse(command(p, s)[1], veto)

    def test_production_controller_selects_and_exits_a_wide_connector(self):
        for side, hoon in ((1, True), (-1, False)):
            bend = [(100+0j, 1.)]
            _arc(bend, side*1.25, 27)
            p, f = bend[-1]
            pin = p+85*f
            lanes = [_strip(1, [(-25, 1), bend[0]], 14), _strip(2, bend, 14),
                     _strip(3, [bend[-1], (pin+28*f, f)], 14)]
            lanes[1]['flags'] = 49
            case = Case(0, 'turn', start(0j, 0., 1+0j, pin, 0.), [], Scene(Network(lanes)),
                        False, '', (1, 2, 3), 'fixture')
            trace = []
            result = run(case, 'full', trace=trace, hoon=hoon)
            self.assertTrue(result['arrived'])
            self.assertFalse(result['collision'])
            pulses = [i for i, row in enumerate(trace) if row[8] and row[4] > 7]
            self.assertGreaterEqual(len(pulses), 6)
            self.assertTrue(any(row[6] > .6 and not row[8]
                                for row in trace[pulses[-1]+1:pulses[-1]+36]))
