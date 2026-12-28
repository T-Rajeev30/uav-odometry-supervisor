"""System-level covariance built from residuals and trust, never from the
covariance fields of the incoming messages (local publishes all zeros)."""
import math


def inflate(*scores):
    """1 when everything is fully trusted, x4 for each source that is not."""
    f = 1.0
    for s in scores:
        f *= (2.0 - s) ** 2
    return f


class CovarianceModel(object):
    def __init__(self, cfg):
        self.c = cfg["covariance"]
        self.base_xy = self.c["sigma_start_m"] ** 2   # variance at the last absolute fix
        self.distance = 0.0                    # flown since then on trusted odometry
        self.total_distance = 0.0
        self.coast_s = 0.0                     # time with no trusted odometry
        self.coast_var = 0.0
        self.no_yaw_s = 0.0
        self.localised_once = False
        self._t = None
        self.value = None

    def on_gps(self):
        """An accepted fix bounds the horizontal error again."""
        self.base_xy = self.c["sigma_gps_m"] ** 2
        self.distance, self.coast_var = 0.0, 0.0

    def update(self, t, speed, vel_residual, odom_trusted, baro_ok, gps_ok, lidar_ok,
               yaw_spread, n_yaw, score):
        """speed: m/s from trusted odometry or None. odom_trusted: number of trusted
        odometry streams. yaw_spread: worst residual between trusted headings (rad)."""
        c = self.c
        dt = 0.0 if self._t is None else max(0.0, min(t - self._t, 1.0))
        self._t = t
        if odom_trusted:
            self.distance += (speed or 0.0) * dt
            self.total_distance += (speed or 0.0) * dt
            self.coast_s, self.localised_once = 0.0, True
        elif self.localised_once:              # before that we are parked, not coasting
            before = self._coast(self.coast_s)
            self.coast_s += dt
            self.coast_var += self._coast(self.coast_s) - before
        self.no_yaw_s = 0.0 if n_yaw else self.no_yaw_s + dt

        drift = (c["drift_frac"] * self.distance) ** 2
        xy = (self.base_xy + drift + self.coast_var) * inflate(score["odom_local"], score["odom_enu"], score["gps"])

        # height: independent sources add information
        info = 1.0 / (c["sigma_start_m"] ** 2 + drift + self.coast_var)
        info += baro_ok / c["sigma_baro_m"] ** 2
        info += gps_ok / (1.5 * c["sigma_gps_m"]) ** 2
        info += lidar_ok / (1.5 * c["sigma_baro_m"]) ** 2     # terrain is unknown
        z = inflate(score["baro"], score["odom_local"]) / info

        if odom_trusted:
            v = (c["sigma_vel"] ** 2 + vel_residual ** 2) / odom_trusted
        else:
            v = c["sigma_vel"] ** 2 + (c["coast_accel"] * self.coast_s) ** 2
        v *= inflate(score["odom_local"], score["odom_enu"])

        yaw = math.radians(c["sigma_yaw_deg"]) ** 2 + yaw_spread ** 2
        yaw += (math.radians(c["yaw_coast_deg_s"]) * self.no_yaw_s) ** 2
        yaw *= inflate(score["heading_1"], score["heading_2"])

        cap = lambda x: min(x, c["max_var"])
        self.value = {"pos_var_xyz": [cap(xy), cap(xy), cap(z)],
                      "vel_var_xyz": [cap(v), cap(v), cap(1.5 * v)], "yaw_var": cap(yaw)}
        return self.value

    def local_frame_position_var(self):
        """/odometry/local is never corrected by GPS, so relative to its own origin it
        carries the drift of the whole flight. This goes into the gated message."""
        extra = (self.c["drift_frac"] * self.total_distance) ** 2
        return [min(v + extra, self.c["max_var"]) for v in self.value["pos_var_xyz"]]

    def _coast(self, s):
        return (self.c["sigma_vel"] * s + 0.5 * self.c["coast_accel"] * s * s) ** 2
