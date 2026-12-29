"""Read-only journey diagnostics. Durations are simulated seconds, speeds m/s.

Station splits describe the original planned line. They include time waiting
and backing up, and stop at a route replacement. A sampled slip angle is a
velocity proxy, not proof of oversteer, drift control or tyre saturation.
"""

from math import atan2, degrees, hypot, isfinite


def _value(x):
    return round(x, 4) if x is not None and isfinite(x) else None


def _mean(values):
    return _value(sum(values)/len(values)) if values else None


class _Episode:
    """Group excursions until a sustained return to ordinary forward motion."""

    def __init__(self):
        self.start = None
        self.clear = self.duration = 0.
        self.recoveries = []

    def sample(self, t, dt, active, settled):
        if active:
            self.duration += dt
            if self.start is None:
                self.start = t-dt
        if self.start is not None:
            self.clear = self.clear+dt if settled else 0.
            if self.clear >= .3-1e-9:
                self.recoveries.append(t-self.start)
                self.start = None
                self.clear = 0.

    def metrics(self, prefix):
        return {prefix+"_s": _value(self.duration),
                prefix+"_events": len(self.recoveries)+int(self.start is not None),
                prefix+"_recoveries": len(self.recoveries),
                prefix+"_recovery_s": _mean(self.recoveries),
                prefix+"_unresolved": self.start is not None}


class Sectors:
    """One instance per rollout. No feedback to the policy or the score."""

    def __init__(self):
        self.road = self.last = self.goal = self.start = None
        self.origin = self.high = self.previous = 0
        self.milestones = []
        self.next = 25
        self.changed = False
        self.corner = None
        self.corners = []
        self.slip = _Episode()
        self.reverse = _Episode()
        self.peak_slip = self.stationary = self.longest = 0.
        self.immobile = self.commanded_stop = 0.
        self.stops = self.invalid = 0

    def _progress(self, pilot, t, speed):
        if pilot is None or self.changed:
            return
        road, i = pilot.road, pilot.i
        if self.road is None:
            self.road = road
            self.origin = self.previous = self.high = i
        elif road is not self.road:
            # A shorter or longer replacement has no common station origin.
            self.changed = True
            return
        if i > self.high:
            while i >= self.origin+self.next:
                # Interpolate only the final forward crossing. Reversing
                # cannot erase a split or replay a previously passed bend.
                share = (self.origin+self.next-self.previous)/(i-self.previous)
                cross = self.last + share*(t-self.last)
                self.milestones.append(dict(station=self.next, time_s=_value(cross-self.start)))
                self.next += 25 if self.next < 100 else 100
            for j in range(self.high+1, i+1):
                k = road.k[j]
                # Hysteresis avoids counting curvature noise at the exit.
                if self.corner is not None and (abs(k)<.015 or k*self.corner["peak_k"]<0):
                    self.corner.update(exit_station=j, exit_mps=_value(speed))
                    self.corners.append(self.corner)
                    self.corner = None
                if self.corner is None and abs(k)>=.025:
                    self.corner = dict(entry_station=j, entry_mps=_value(speed), peak_k=0.)
                if self.corner is not None and abs(k)>abs(self.corner["peak_k"]):
                    self.corner.update(peak_k=_value(k), apex_station=j, apex_mps=_value(speed))
            self.high = i
        self.previous = i

    def tick(self, pilot, s, cmd, label):
        # Do not infer missed observations from the latest speed or command.
        t, dt, v, speed = s.t, s.dt, s.planar, s.speed
        if (not all(map(isfinite, (t,dt,v,speed,s.fx,s.fy,s.vx,s.vy)))
                or dt<=0 or (self.last is not None and t<=self.last)):
            self.invalid += 1
            return
        if self.last is None:
            self.start = t-dt
        else:
            if t-self.last>dt+.001:
                # A missed frame cannot prove continuous recovery or rest.
                self.slip.clear = self.reverse.clear = self.stationary = 0.
            dt = min(dt,t-self.last)
        if self.goal is None and (s.gx or s.gy or s.gz):
            self.goal = s.gx, s.gy, s.gz
        near = (self.goal is not None and hypot(s.x-self.goal[0],s.y-self.goal[1])<=4
                and abs(s.z-self.goal[2])<=2)
        stopped = v<.3 and not near and label!="arrived"
        before = self.stationary
        self.stationary = before+dt if stopped else 0.
        self.longest = max(self.longest,self.stationary)
        if self.stationary >= 2.-1e-9:
            # Include the first two seconds only after the dwell qualifies.
            first = before < 2.-1e-9
            self.stops += int(first)
            self.immobile += self.stationary if first else dt
        if stopped and cmd[1]>.5:
            self.commanded_stop += dt
        side = abs(s.vy*s.fx-s.vx*s.fy)
        if speed>6:
            self.peak_slip = max(self.peak_slip,degrees(atan2(side,speed)))
        self.slip.sample(t,dt,speed>6 and side>.1*speed,speed>6 and side<.06*speed)
        self.reverse.sample(t,dt,speed<-.14,speed>1.)
        self._progress(pilot,t,v)
        self.last = t

    def finish(self, result, s):
        """Return completed corners and mean recovery times. None means unobserved.

        A reverse recovery ends after .3 s moving forward above 1 m/s. A slip
        recovery needs .3 s below the release threshold at forward speed.
        Long stops can include queues. Contact speed is ego speed at detection.
        Box motion comes only from the contact oracle. Damage and wanted
        level outcomes remain unknown.
        """
        motion = result.get("contact_motion", {}) if result.get("collision") else {}
        first = next((m["time_s"] for m in self.milestones if m["station"]==100),None)
        return dict(first_100_s=first, milestones=list(self.milestones),
                    route_changed=self.changed, station_progress=self.high-self.origin,
                    corners=list(self.corners), incomplete_corner=self.corner is not None,
                    corner_entry_mps=_mean([c["entry_mps"] for c in self.corners]),
                    corner_exit_mps=_mean([c["exit_mps"] for c in self.corners]),
                    peak_slip_deg=_value(self.peak_slip),
                    **self.slip.metrics("slip"), **self.reverse.metrics("reverse"),
                    immobilized_s=_value(self.immobile), immobilizations=self.stops,
                    longest_stop_s=_value(self.longest),
                    stopped_throttle_s=_value(self.commanded_stop),
                    immobilized=result.get("reason") in ("immobilized","no net progress"),
                    collision_speed_mps=_value(s.planar) if result.get("collision") else None,
                    relative_mps=_value(motion.get("relative_mps")),
                    normal_mps=_value(motion.get("normal_mps")),
                    damage=None, police_evasion=None, invalid_samples=self.invalid)
