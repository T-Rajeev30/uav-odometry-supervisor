"""Three-way heading vote: imu_1 compass, imu_2 compass, odometry yaw.

A single disagreement says something is wrong but not what. With three sources the
one that appears in both failing pairs is the culprit.
"""
import math

from .health import OK, WARN, BAD, HEALTHY, HealthLatch
from .math_utils import History

SOURCES = ("imu_1", "imu_2", "odom")
PAIRS = (("imu_1", "imu_2"), ("imu_1", "odom"), ("imu_2", "odom"))


class HeadingMonitor(object):
    def __init__(self, cfg):
        self.c = cfg["heading"]
        self.latch = {}
        for s in SOURCES:
            self.latch[s] = HealthLatch(2, self.c["recover_s"], 15)
            self.latch[s].level, self.latch[s].trusted = HEALTHY, True
        self.diff = {p: History(6.0, 0.35) for p in PAIRS}
        self.baseline = {}
        self.residual = {}                     # rad, valid pairs only
        self._t = None

    def update(self, t, yaws):
        """yaws: source -> unwrapped yaw (rad) or None when not usable."""
        dt = 0.0 if self._t is None else min(t - self._t, 1.0)
        self._t = t
        failing, checked = set(), set()
        self.residual = {}
        for pair in PAIRS:
            a, b = yaws.get(pair[0]), yaws.get(pair[1])
            if a is None or b is None:
                self.diff[pair].clear()
                continue
            # Unwrapped yaws can restart a full turn apart after a dropout.
            d = a - b
            if pair in self.baseline:
                d -= 2 * math.pi * round((d - self.baseline[pair]) / (2 * math.pi))
            else:
                self.baseline[pair] = d
            self.diff[pair].add(t, (d,))
            change = self.diff[pair].delta(t, self.c["window_s"])
            self.residual[pair] = d - self.baseline[pair]
            checked.add(pair)
            if (abs(math.degrees(self.residual[pair])) > self.c["offset_deg"]
                    or (change and abs(math.degrees(change[0])) > self.c["rate_deg"])):
                failing.add(pair)

        for s in SOURCES:
            mine = [p for p in checked if s in p]
            if not mine:
                continue
            bad = [p for p in mine if p in failing]
            if len(mine) == 2 and len(bad) == 2:
                verdict = BAD
            elif len(checked) == 1 and bad:
                verdict = WARN                 # two sources left, cannot isolate
            else:
                verdict = OK
            self.latch[s].update(t, verdict)

        # Compass offsets wander slowly with heading; follow that, never a fault.
        for p in checked - failing:
            if all(self.latch[s].trusted for s in p):
                self.baseline[p] += dt / self.c["baseline_tau_s"] * self.residual[p]

    def shift_baseline(self, source, change):
        """Accept a known mounting rotation of `source`."""
        for p in PAIRS:
            if source in p and p in self.baseline:
                self.baseline[p] += change if p[0] == source else -change
