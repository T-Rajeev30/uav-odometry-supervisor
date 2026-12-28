"""Wires the monitors together. No ROS in here, so tests and offline replay run
exactly the code that flies."""
import math
import time

from .calibration_monitor import CalibrationMonitor
from .covariance import CovarianceModel
from .heading_monitor import HeadingMonitor
from .health import BAD, DEAD, HEALTHY, worst
from .math_utils import rot2
from .odometry_monitor import OdometryMonitor, OdometryPair
from .sensor_monitors import BaroMonitor, GpsMonitor, ImuMonitor, LidarMonitor
from .state_machine import DEGRADED, TRACKING, TrackingStateMachine

SENSORS = ("imu_1", "imu_2", "baro", "lidar", "odom_local", "odom_enu", "gps")


class SupervisorCore(object):
    def __init__(self, cfg, emit):
        """emit(record, diagnostics) is called for every heartbeat and transition."""
        self.cfg, self.emit = cfg, emit
        self.imu = {n: ImuMonitor(n, cfg) for n in ("imu_1", "imu_2")}
        self.baro, self.lidar, self.gps = BaroMonitor(cfg), LidarMonitor(cfg), GpsMonitor(cfg)
        self.local, self.enu = OdometryMonitor("odom_local", cfg), OdometryMonitor("odom_enu", cfg)
        self.pair = OdometryPair(self.local, self.enu, cfg)
        self.heading = HeadingMonitor(cfg)
        self.calib = CalibrationMonitor(cfg, self.imu["imu_1"], self.imu["imu_2"], self.heading)
        self.cov = CovarianceModel(cfg)
        self.fsm = TrackingStateMachine(cfg)
        self.monitors = {"imu_1": self.imu["imu_1"], "imu_2": self.imu["imu_2"], "baro": self.baro,
                         "lidar": self.lidar, "odom_local": self.local, "odom_enu": self.enu, "gps": self.gps}
        self.eval_dt = 1.0 / cfg["eval_rate_hz"]
        self.beat_every = int(round(cfg["eval_rate_hz"] / cfg["heartbeat_hz"]))
        self.start, self._tick = None, 0
        self._last_key = None
        self.ground_z = None
        self.proc_ms = 0.0
        self.impaired = []

    # ---- inputs. `now` is arrival time, `stamp` is measurement time -------------

    def on_imu(self, name, stamp, now, q, w, a):
        self.imu[name].on_message(stamp, now, q, w, a)

    def on_baro(self, stamp, now, pressure, altitude):
        self.baro.on_message(stamp, now, pressure, altitude, self._climb)

    def on_lidar(self, stamp, now, rng, rmin, rmax):
        pos = self._odometry().pose.at(stamp)
        height = None if pos is None or self.ground_z is None else pos[2] - self.ground_z
        self.lidar.on_message(stamp, now, rng, rmin, rmax, height, self._climb)

    def on_enu(self, stamp, now, p, q, v):
        self.enu.on_message(stamp, now, p, q, v, self._imu_dv, 0.0)
        if self.ground_z is None:
            self.ground_z = p[2]

    def on_local(self, stamp, now, p, q, v):
        """Returns True when this message may be forwarded."""
        self.local.on_message(stamp, now, p, q, v, self._imu_dv, self.pair.offset(), self.pair.check)
        if self.pair.blame_enu:
            self.enu.latch.update(now, BAD)
            self.enu.reason = "velocity disagrees with local"
            self.pair.blame_enu = False
        return self.odometry_gate()

    def on_gps(self, stamp, now, status, lat, lon, alt):
        """Returns True when this fix may be forwarded."""
        where = {}
        if self.enu.trusted and self.enu.pose.at(stamp):
            where["enu"] = self.enu.pose.at(stamp)[:3]
        if self.local.trusted and self.local.pose.at(stamp):
            x, y, z, _ = self.local.pose.at(stamp)
            where["local"] = rot2(self.pair.offset(), x, y) + (z,)
        self.gps.on_message(stamp, now, status, lat, lon, alt, where)
        good = self.gps_gate()
        if good:
            self.cov.on_gps()
        return good

    # ---- shared lookups ---------------------------------------------------------

    def _odometry(self):
        return self.local if self.local.trusted and not self.enu.trusted else self.enu

    def _climb(self, t, window):
        d = self._odometry().pose.delta(t, window)
        return None if d is None else d[2]

    def _imu_dv(self, t, window):
        """imu_2 first: its healthy residual is about half that of imu_1."""
        for n in ("imu_2", "imu_1"):
            if self.imu[n].trusted and self.heading.latch[n].trusted:
                d = self.imu[n].dv.delta(t, window)
                if d is not None:
                    return d
        return None

    def odometry_gate(self):
        return self.local.trusted and self.local.passing and self.fsm.state in (TRACKING, DEGRADED)

    def gps_gate(self):
        return self.gps.trusted and self.gps.passing

    # ---- evaluation -------------------------------------------------------------

    def step(self, now):
        """Advance to `now`, evaluating on a fixed grid so results do not depend on
        how often we are called."""
        if self.start is None:
            self.start = now
        while self.start + self._tick * self.eval_dt <= now:
            self._evaluate(self.start + self._tick * self.eval_dt, self._tick % self.beat_every == 0)
            self._tick += 1

    def _evaluate(self, t, beat):
        began = time.time()
        for m in self.monitors.values():
            m.check_silence(t)
        if beat:
            self._slow_checks(t)

        self.impaired = [n for n in SENSORS if self._distrusted(n)]
        if self.calib.pending is not None:
            self.impaired.append("shock")
        ready = all(self.health(n) == HEALTHY for n in SENSORS if n != "gps")
        state = self.fsm.update(t, ready, self.local.trusted, bool(self.impaired))

        health = {n: self.health(n) for n in SENSORS}
        overall = self.calib.overall(self.imu["imu_1"].trusted)
        key = (state, tuple(health[n] for n in SENSORS), overall)
        changed = self._last_key is not None and key != self._last_key
        self._last_key = key
        if changed or beat:
            self.proc_ms = max(self.proc_ms, 1e3 * (time.time() - began))
        for event, due in (("TRANSITION", changed), ("HEARTBEAT", beat)):
            if due:
                self.emit(self._record(t, event, state, health, overall), self._diagnostics())

    def _distrusted(self, name):
        """Drives the tracking state. GPS counts only once it has been acquired: the
        mission is VIO-first, so 'no fix yet' on the ground is not a fault."""
        if name == "gps" and not self.gps.acquired:
            return False
        heading = self.heading.latch.get(name)
        return not self.monitors[name].trusted or (heading is not None and not heading.trusted)

    def health(self, name):
        level = self.monitors[name].level
        source = "odom" if self.monitors[name] is self._odometry() else name
        if level != DEAD and source in self.heading.latch:
            level = worst(level, self.heading.latch[source].level)
        return level

    def _slow_checks(self, t):
        """10 Hz: heading vote, calibration, covariance."""
        tq = t - 0.15                          # local odometry arrives ~0.1 s late
        yaws = {}
        for n, m in self.imu.items():
            att = m.attitude.at(tq) if m.trusted else None
            yaws[n] = att[2] if att else None
        odom = self._odometry()
        pose = odom.pose.at(tq) if odom.trusted else None
        if odom is self.local and self.pair.yaw_offset is None:
            pose = None                        # local yaw means nothing until aligned to ENU
        yaws["odom"] = pose[3] + (self.pair.offset() if odom is self.local else 0.0) if pose else None
        self.heading.update(t, yaws)
        self.calib.update(t)

        vel = odom.vel.at(tq) if odom.trusted else None
        ok_yaw = [n for n in ("imu_1", "imu_2") if yaws[n] is not None and self.heading.latch[n].trusted]
        spread = [abs(r) for p, r in self.heading.residual.items()
                  if all(self.heading.latch[s].trusted for s in p)]
        score = {n: self.monitors[n].score if self.monitors[n].trusted else 0.0 for n in SENSORS}
        score["heading_1"] = score["imu_1"] if "imu_1" in ok_yaw else 0.0
        score["heading_2"] = score["imu_2"] if "imu_2" in ok_yaw else 0.0
        self.scores = score
        self.cov.update(
            t, math.hypot(vel[0], vel[1]) if vel else None,
            self.pair.residual if self.local.trusted and self.enu.trusted else 0.0,
            int(self.local.trusted) + int(self.enu.trusted), int(self.baro.trusted), int(self.gps.trusted),
            int(self.lidar.trusted and self.lidar.has_echo), max(spread) if spread else 0.0,
            len(ok_yaw) + int(yaws["odom"] is not None), score)

    def _record(self, t, event, state, health, overall):
        proc, self.proc_ms = self.proc_ms, 0.0
        return {
            "stamp": t, "event_type": event, "tracking_status": state, "sensor_health": health,
            "calibration_state": {"imu_1_extrinsic_shifted": self.calib.shifted,
                                  "imu_bias_healthy": self.calib.bias_healthy, "overall_status": overall},
            "covariance": self.cov.value,
            "gated_odometry_active": self.odometry_gate(), "gated_gps_active": self.gps_gate(),
            "proc_latency_ms": proc,
        }

    def _diagnostics(self):
        """Everything the strict schema has no room for."""
        deg = lambda x: round(math.degrees(x), 2)
        return {
            "confidence": {k: round(v, 3) for k, v in self.scores.items()},
            "reasons": {n: m.reason for n, m in self.monitors.items() if m.reason},
            "impaired": self.impaired,
            "latency_s": {n: round(m.timing.latency, 4) for n, m in self.monitors.items()},
            "yaw_residual_deg": {"%s-%s" % p: deg(r) for p, r in self.heading.residual.items()},
            "local_vs_enu_mps": round(self.pair.residual, 3),
            "imu_vs_local_mps": self.local.imu_residual, "imu_vs_enu_mps": self.enu.imu_residual,
            "gps_innovation_m": round(self.gps.innovation, 2),
            "tilt_change_deg": round(self.calib.last_tilt_change, 2),
            "gyro_bias": [round(b, 4) for b in self.calib.bias],
        }
