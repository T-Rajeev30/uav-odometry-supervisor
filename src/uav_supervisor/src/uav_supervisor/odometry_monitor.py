"""Odometry checks: self-consistency, IMU cross-check, and local vs ENU."""
import math

from .health import OK, BAD, Monitor
from .math_utils import History, confidence, finite, quat_ok, quat_to_rpy, rot2, wrap


class OdometryMonitor(Monitor):
    """Checks one stream can answer alone, or with the IMU as referee."""

    def __init__(self, name, cfg):
        super(OdometryMonitor, self).__init__(name, cfg)
        self.c = cfg["odometry"]
        self.pose = History(6.0, 0.5)          # x, y, z, unwrapped yaw
        self.vel = History(6.0, 0.5)
        self.ref = None                        # last accepted (t, p, v)
        self.imu_residual = None
        self._yaw = None

    def on_message(self, stamp, now, p, q, v, imu_dv, yaw_to_enu, peer_check=None):
        """imu_dv(t, window) -> world horizontal dv from a trusted IMU, or None.
        peer_check(stamp) -> (severity, score, reason), evaluated before the verdict."""
        c = self.c
        if not (finite(*p) and finite(*v) and quat_ok(q)):
            return self.finish(now, stamp, BAD, 0.0, "corrupted message")
        if self.pose.t and stamp <= self.pose.t[-1]:
            return self.finish(now, stamp, BAD, 0.0, "stamp went backwards")
        severity, score, reason = OK, 1.0, ""

        if self.ref is not None:
            t0, p0, v0 = self.ref
            dt = stamp - t0
            if dt <= 1.0:
                # a position step has to match the velocity the filter itself reports
                step = math.sqrt(sum((b - a - 0.5 * (u + w) * dt) ** 2
                                     for a, b, u, w in zip(p0, p, v0, v)))
                dv = math.sqrt(sum((b - a) ** 2 for a, b in zip(v0, v)))
                score = min(confidence(step, c["step_max_m"]), confidence(dv, c["dv_step_max"]))
                if score == 0.0:
                    severity, reason = BAD, "discontinuity"

        yaw = quat_to_rpy(q)[2]
        self._yaw = yaw if self._yaw is None else self._yaw + wrap(yaw - self._yaw)
        self.pose.add(stamp, tuple(p) + (self._yaw,))
        self.vel.add(stamp, v)

        self.imu_residual = None
        mine, imu = self.vel.delta(stamp, c["imu_window_s"]), imu_dv(stamp, c["imu_window_s"])
        if mine is not None and imu is not None:
            x, y = rot2(yaw_to_enu, mine[0], mine[1])
            self.imu_residual = math.hypot(x - imu[0], y - imu[1])
            score = min(score, confidence(self.imu_residual, c["imu_dv_max"]))
            if self.imu_residual > c["imu_dv_max"]:
                severity, reason = BAD, "acceleration not seen by IMU"

        if peer_check is not None:
            s, k, r = peer_check(stamp)
            score = min(score, k)
            if s > severity:
                severity, reason = s, r

        was_trusted = self.trusted
        # Once distrusted, follow the stream so probation judges its present behaviour.
        if severity == OK or not was_trusted:
            self.ref = (stamp, tuple(p), tuple(v))
        self.finish(now, stamp, severity, score, reason)
        return severity


class OdometryPair(object):
    """Compares /odometry/local with /odometry/enu.

    The frames differ by an arbitrary yaw and origin, so absolute positions cannot be
    subtracted. The yaw offset is learned while both are trusted and velocities are
    compared in ENU. On a mismatch the pair decides who is wrong.
    """

    def __init__(self, local, enu, cfg):
        self.local, self.enu, self.c = local, enu, cfg["odometry"]
        self.yaw_offset = None                 # enu yaw - local yaw
        self.residual = 0.0
        self.anchor = None                     # (local xy, enu xy) at the last good moment
        self.blame_enu = False                 # set by check(), consumed by the core
        self._t = None
        self._returning = {"local": False, "enu": False}

    def offset(self):
        return self.yaw_offset or 0.0

    def check(self, stamp):
        """Called while a local message is being judged."""
        self.blame_enu = False
        vl, ve = self.local.vel.at(stamp), self.enu.vel.at(stamp)
        pl, pe = self.local.pose.at(stamp), self.enu.pose.at(stamp)
        if None in (vl, ve, pl, pe):
            return OK, 1.0, ""
        measured = wrap(pe[3] - pl[3])
        if self.yaw_offset is None:
            self.yaw_offset = measured
        x, y = rot2(self.yaw_offset, vl[0], vl[1])
        self.residual = math.hypot(x - ve[0], y - ve[1])
        score = confidence(self.residual, self.c["peer_dv_max"])
        if self.residual > self.c["peer_dv_max"]:
            local_bad, self.blame_enu = self._who_is_wrong()
            return (BAD, 0.0, "velocity disagrees with ENU") if local_bad else (OK, 1.0, "")

        if self.local.trusted and self.enu.trusted:
            dt = 0.0 if self._t is None else min(max(stamp - self._t, 0.0), 1.0)
            self.yaw_offset += dt / self.c["yaw_offset_tau_s"] * wrap(measured - self.yaw_offset)
            self.anchor = (pl[:2], pe[:2])
            self._returning = {"local": False, "enu": False}
        else:
            self._check_return(pl, pe)
        self._t = stamp
        return OK, score, ""

    def _who_is_wrong(self):
        """(local is wrong, enu is wrong). Existing distrust decides first, then the
        IMU residual. If neither helps we cannot isolate the fault and drop both."""
        if self.local.trusted != self.enu.trusted:
            return not self.local.trusted, not self.enu.trusted
        a, b = self.local.imu_residual, self.enu.imu_residual
        if a is not None and b is not None and max(a, b) > 1.0:
            if a > 1.5 * b:
                return True, False
            if b > 1.5 * a:
                return False, True
        return True, True

    def _check_return(self, pl, pe):
        """A returning stream should come back where the other says it is. If not, its
        frame was reset, which is acceptable only after a much longer probation."""
        if self.anchor is None or self.local.trusted == self.enu.trusted:
            return
        name, mon = ("local", self.local) if not self.local.trusted else ("enu", self.enu)
        if self._returning[name]:
            return
        self._returning[name] = True
        (l0, e0) = self.anchor
        x, y = rot2(self.yaw_offset, pl[0] - l0[0], pl[1] - l0[1])
        ex, ey = pe[0] - e0[0], pe[1] - e0[1]
        error, dist = math.hypot(x - ex, y - ey), math.hypot(ex, ey)
        if error > self.c["reanchor_floor_m"] + self.c["reanchor_frac"] * dist:
            mon.latch.extra_hold = self.c["frame_reset_hold_s"]
            mon.reason = "returned %.0f m away" % error
