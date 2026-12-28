"""Mounting (extrinsic) shift and relative gyro bias."""
import math

from .math_utils import wrap


class CalibrationMonitor(object):
    """Shift = a shock felt by imu_1 only, followed by a lasting change of the tilt
    between the two IMUs. Tilt comes from gravity, so a magnetic disturbance cannot
    fake it. The flag latches: a bent mount does not bend back in flight.
    """

    def __init__(self, cfg, imu_1, imu_2, heading):
        self.c = cfg["calibration"]
        self.imu_1, self.imu_2, self.heading = imu_1, imu_2, heading
        self.shifted = False
        self.pending = None                    # stamp of the shock under review
        self.last_tilt_change = 0.0
        self.bias = [0.0, 0.0, 0.0]
        self.bias_healthy = True
        self._seen, self._t = None, None

    def overall(self, imu_1_usable):
        if self.shifted:
            return "SHIFTED"
        # with imu_1 out there is nothing to verify the calibration against
        return "NOMINAL" if self.bias_healthy and imu_1_usable else "DEGRADED"

    def update(self, t):
        self._update_bias(t)
        shock = self.imu_1.shock_t
        if self.pending is None:
            if shock is not None and (self._seen is None or shock > self._seen + 1.0):
                self.pending = self._seen = shock
            return
        if t < self.pending + self.c["settle_s"] + self.c["verify_s"]:
            return
        t0, self.pending = self.pending, None
        self._seen = max(t0, shock)
        other = self.imu_2.shock_t
        whole_airframe = other is not None and abs(other - t0) < 1.0
        if whole_airframe or not self.imu_1.trusted or not self.imu_2.trusted:
            return
        before = self._relative(t0 - self.c["verify_s"], t0 - 0.05)
        after = self._relative(t0 + self.c["settle_s"], t)
        if before is None or after is None:
            return
        self.last_tilt_change = math.degrees(math.hypot(after[0] - before[0], after[1] - before[1]))
        if self.last_tilt_change > self.c["tilt_shift_deg"]:
            self.shifted = True
            yaw = after[2] - before[2]
            # A larger yaw step is not mechanical; leave it to the heading vote.
            if abs(math.degrees(yaw)) < self.c["max_yaw_rebaseline_deg"]:
                self.heading.shift_baseline("imu_1", yaw)

    def _relative(self, t0, t1):
        """Mean imu_1 - imu_2 attitude over an interval."""
        rows = []
        for i in range(12):
            t = t0 + (t1 - t0) * i / 11.0
            a, b = self.imu_1.attitude.at(t), self.imu_2.attitude.at(t)
            if a and b:
                rows.append((a[0] - b[0], a[1] - b[1], wrap(a[2] - b[2])))
        if len(rows) < 6:
            return None
        return [sum(r[k] for r in rows) / len(rows) for k in range(3)]

    def _update_bias(self, t):
        dt = 0.0 if self._t is None else min(t - self._t, 1.0)
        self._t = t
        if self.imu_1.trusted and self.imu_2.trusted:
            k = dt / self.c["bias_tau_s"]
            for i in range(3):
                self.bias[i] += k * (self.imu_1.gyro[i] - self.imu_2.gyro[i] - self.bias[i])
        size, limit = max(abs(b) for b in self.bias), self.c["gyro_bias_max"]
        if size > limit:
            self.bias_healthy = False
        elif size < 0.5 * limit:               # clear well below the trip level
            self.bias_healthy = True
