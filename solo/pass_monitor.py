"""Read-only diagnostics. Call update after all NPC advances and contact checks.

Use observed positions and heading, never the NPC route, the case label or a
future pose. Keep the encounter axis fixed through the alongside transition.
"""
from dataclasses import dataclass


@dataclass
class _Track:
    axis: complex
    origin: complex
    actor: complex
    gap: complex
    lead: bool = False
    crossing: float | None = None
    side: float = 0.
    approach: complex = 0j
    since: float = 0.


class PassMonitor:
    """Count each actor once, after rear clearance.

    A moving pass requires more than 2 m/s at the crossing and on average
    from the last approach sample through clearance. A speed below .3 m/s
    at crossing counts as stopped. Remaining crossings count as slow.
    This conservative straight-axis test may miss passes through bends.
    """
    def __init__(self, bike=False):
        self.moving = set()
        self.stopped = set()
        self.slow = set()
        self._tracks = {}
        self._last = None
        self._wide = .46 if bike else 1.04

    def update(self, s, bodies):
        p, f = complex(s.x,s.y), complex(s.fx,s.fy)
        dt = s.t-self._last if self._last is not None else 0.
        self._last = s.t
        previous = self._tracks if 0 < dt <= .20 else {}
        self._tracks = {}
        # A second vehicle may come into view while already offset alongside
        # the first. Preserve the original line instead of treating the new
        # passing lane as the approach lane.
        cohort = next((t for t in previous.values() if t.lead),None)
        for b in bodies:
            if (b.kind or not b.visible or abs(b.z-s.z)>1.8 or abs(b.p-p)>90
                    or b.key in self.moving or b.key in self.stopped or b.key in self.slow):
                continue
            if abs(b.f)<.9 or abs(f)<.9:
                continue
            t = previous.get(b.key)
            if t is None:
                axis = b.f/abs(b.f)
                origin = p
                if cohort is not None and (axis/cohort.axis).real>.985:
                    axis,origin = cohort.axis,cohort.origin
                first = (b.p-p)/axis
                if first.real<6:
                    continue
                t = _Track(axis,origin,b.p,first)
            if (b.f/t.axis).real<.84 or (f/t.axis).real<.84:
                continue
            gap = (b.p-p)/t.axis
            if abs(gap.imag)>6.6:
                continue
            # An adjacent lane by itself is not evidence of an overtake.
            # A genuine cut-in can still establish itself ahead of us.
            offset = abs(((b.p-t.origin)/t.axis).imag)
            if gap.real>=6 and offset<=2.1:
                t.lead = True
                t.approach,t.since = b.p,s.t
            if not t.lead and gap.real<6:
                continue
            if t.lead and dt:
                motion = (b.p-t.actor)/t.axis
                closing = t.gap.real-gap.real
                # Reject reversed actors, discontinuities and reversing ego.
                if (motion.real<-.2*dt or abs(motion)>55*dt+.05 or
                        not -.2*dt<=motion.real+closing<=70*dt+.05):
                    continue
                clearance = b.wide+self._wide+.15
                if abs(gap.real)<3 and abs(gap.imag)<clearance:
                    continue
                if t.gap.real>0>=gap.real:
                    # Interpolate the crossing, including one long hitch frame.
                    y = t.gap.imag+(gap.imag-t.gap.imag)*t.gap.real/closing
                    if (abs(y)<clearance or offset>2.1 or
                            t.crossing is not None):
                        continue
                    t.crossing,t.side = motion.real/dt,y
                if t.crossing is not None:
                    if gap.real>0 or (abs(gap.real)<3 and gap.imag*t.side<=0):
                        continue
                    if gap.real<=-max(6.,b.half+3.5):
                        # Require sustained forward movement, not one
                        # velocity spike at the instant of crossing.
                        average = ((b.p-t.approach)/t.axis).real/(s.t-t.since)
                        bucket = (self.moving if min(t.crossing,average)>2.000001 else
                                  self.stopped if t.crossing<.3 else self.slow)
                        bucket.add(b.key)
                        continue
            t.actor,t.gap = b.p,gap
            self._tracks[b.key] = t
