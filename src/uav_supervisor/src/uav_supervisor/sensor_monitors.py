"""Per-sensor validity checks: IMU, barometer, LiDAR, GPS."""
import math
from collections import deque

from .health import OK, WARN, BAD, HEALTHY, Monitor
from .math_utils import G, History, confidence, finite, quat_ok, quat_to_rpy, rotate_xy, wrap


class ImuMonitor(Monitor):
    """Plausibility of one IMU, plus the integrals other checks need."""

    def __init__(self, name, cfg):
        super(ImuMonitor, self).__init__(name, cfg)
        self.c = cfg["imu"]
        self.recent = deque()                  # (t, sample was bad)
        self.n_bad = 0
        self.attitude = History(5.0, 0.1)      # roll, pitch, unwrapped yaw
        self.dv = History(5.0, 0.1)            # integral of world-frame horizontal accel
        self.gyro = None
        self.shock_t = None
        self._prev, self._same = None, 0
        self._t, self._sum, self._yaw = None, [0.0, 0.0], None

    def on_message(self, stamp, now, q, w, a):
        valid = quat_ok(q) and finite(*w) and finite(*a)
        dev = abs(math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2) - G) if valid else float("inf")
        rate = math.sqrt(w[0] ** 2 + w[1] ** 2 + w[2] ** 2) if valid else float("inf")
        self._same = self._same + 1 if (a, w) == self._prev else 0
        self._prev = (a, w)
        frozen = self._same >= self.c["frozen_n"]
        bad = not valid or frozen or dev > self.c["accel_dev_max"] or rate > self.c["gyro_max"]

        self.recent.append((now, bad))
        self.n_bad += bad
        while self.recent[0][0] < now - self.c["bad_window_s"]:
            self.n_bad -= self.recent.popleft()[1]
        fraction = self.n_bad / float(max(len(self.recent), 10))

        if valid and dev > self.c["shock_accel_dev"]:
            self.shock_t = stamp
        if not bad:
            self._integrate(stamp, q, w, a)
        severity = BAD if fraction > self.c["bad_fraction"] else OK
        return self.finish(now, stamp, severity, confidence(fraction, self.c["bad_fraction"]),
                           "frozen" if frozen else "implausible samples")

    def _integrate(self, t, q, w, a):
        self.gyro = w
        dt = t - self._t if self._t is not None else 0.0
        if dt < 0:
            return
        self._t = t
        if dt > 0.1:                           # never integrate across a gap
            self.dv.clear()
            self.attitude.clear()
            dt = 0.0
        ax, ay = rotate_xy(q, a)
        self._sum[0] += ax * dt
        self._sum[1] += ay * dt
        if self.dv.t and t - self.dv.t[-1] < 0.018:   # 50 Hz of history is plenty
            return
        roll, pitch, yaw = quat_to_rpy(q)
        self._yaw = yaw if self._yaw is None else self._yaw + wrap(yaw - self._yaw)
        self.attitude.add(t, (roll, pitch, self._yaw))
        self.dv.add(t, self._sum)


class BaroMonitor(Monitor):
    def __init__(self, cfg):
        super(BaroMonitor, self).__init__("baro", cfg)
        self.c = cfg["baro"]
        self.alt = History(5.0, 1.0)           # accepted samples only

    def on_message(self, stamp, now, pressure, altitude, climb):
        """climb(t, window) -> odometry height change, or None."""
        c = self.c
        severity, score, reason = OK, 1.0, ""
        if not finite(pressure, altitude) or not 300.0 < pressure < 1100.0:
            severity, score, reason = BAD, 0.0, "pressure out of range"
        else:
            isa = 44330.0 * (1.0 - (pressure / 1013.25) ** 0.1903)
            score = confidence(isa - altitude, c["isa_mismatch_m"])
            if score == 0.0:
                severity, reason = BAD, "altitude does not match pressure"
            elif self.alt.t:
                dt = stamp - self.alt.t[-1]
                limit = c["jump_floor_m"] + c["max_rate"] * max(dt, 0.0)
                if abs(altitude - self.alt.v[-1][0]) > limit:
                    severity, score, reason = BAD, 0.0, "jump"
        if severity == OK:
            self.alt.add(stamp, (altitude,))
            mine, odom = self.alt.delta(stamp, c["window_s"]), climb(stamp, c["window_s"])
            if mine is not None and odom is not None:
                err = abs(mine[0] - odom)
                score = min(score, confidence(err, c["dz_bad_m"]))
                if err > c["dz_warn_m"]:
                    severity, reason = (BAD if err > c["dz_bad_m"] else WARN), "climb disagrees with odometry"
        return self.finish(now, stamp, severity, score, reason)


class LidarMonitor(Monitor):
    """The LW20 returns -1 when there is no echo. At 100 m that is normal, near the
    ground it is not, so the verdict depends on the expected height."""

    def __init__(self, cfg):
        super(LidarMonitor, self).__init__("lidar", cfg)
        self.c = cfg["lidar"]
        self.range = History(4.0, 0.1)
        self.has_echo = False

    def on_message(self, stamp, now, rng, rmin, rmax, height, climb):
        """height: estimated metres above take-off, or None."""
        severity, score, reason = OK, 1.0, ""
        self.has_echo = finite(rng) and rmin <= rng <= rmax
        if self.has_echo:
            self.range.add(stamp, (rng,))
            mine, odom = self.range.delta(stamp, self.c["window_s"]), climb(stamp, self.c["window_s"])
            if mine is not None and odom is not None:
                err = abs(mine[0] - odom)
                score = confidence(err, 2 * self.c["dz_warn_m"])
                if err > self.c["dz_warn_m"]:
                    severity, reason = WARN, "terrain step or range noise"
        elif not finite(rng) or (height is not None and height < self.c["reliable_agl_m"]):
            severity, score, reason = BAD, 0.0, "no echo at low altitude"
        return self.finish(now, stamp, severity, score, reason)


class GpsMonitor(Monitor):
    """Innovation test: displacement since the last good fix, GPS vs odometry.
    Using displacement keeps slow VIO drift out of the residual."""

    def __init__(self, cfg):
        super(GpsMonitor, self).__init__("gps", cfg)
        self.c = cfg["gps"]
        self.origin = None
        self.ref = None                        # t, (e, n, u), odometry positions there
        self.acquired = False
        self.innovation = 0.0
        self.rejected = 0

    def to_enu(self, lat, lon, alt):
        if self.origin is None:
            self.origin = (lat, lon, alt)
        lat0, lon0, alt0 = self.origin
        return (math.radians(lon - lon0) * 6378137.0 * math.cos(math.radians(lat0)),
                math.radians(lat - lat0) * 6356752.0, alt - alt0)

    def on_message(self, stamp, now, status, lat, lon, alt, odom_pos):
        """odom_pos: {"enu": (x, y, z), "local": ...} for the trusted odometries, both
        already rotated to ENU. Origins differ, so only like is compared with like."""
        c = self.c
        if status < 0 or not finite(lat, lon, alt) or abs(lat) > 90 or abs(lon) > 180 or (lat == 0 and lon == 0):
            return self.finish(now, stamp, BAD, 0.0, "no valid fix")
        p = self.to_enu(lat, lon, alt)
        severity, score, reason = OK, 1.0, ""
        if self.ref is not None and stamp - self.ref[0] <= c["reanchor_s"]:
            t0, p0, o0 = self.ref
            dt = stamp - t0
            d = [a - b for a, b in zip(p, p0)]
            source = next((k for k in ("enu", "local") if k in odom_pos and k in o0), None)
            if source:
                d = [x - (a - b) for x, a, b in zip(d, odom_pos[source], o0[source])]
                limit = c["innov_floor_m"] + c["innov_rate"] * dt
            else:
                limit = c["innov_floor_m"] + c["max_speed"] * dt
            self.innovation = math.hypot(d[0], d[1])
            score = min(confidence(self.innovation, limit),
                        confidence(d[2], c["vert_floor_m"] + c["vert_rate"] * dt))
            if score == 0.0:
                severity, reason = BAD, "position jump %.0f m" % self.innovation
        if severity == OK:
            self.ref = (stamp, p, odom_pos)
            self.rejected = 0
        else:
            self.rejected += 1
        self.finish(now, stamp, severity, score, reason)
        if self.latch.level == HEALTHY:
            self.acquired = True
        return severity
