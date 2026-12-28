#!/usr/bin/env python3
"""ROS1 wrapper around SupervisorCore: subscriptions, clock, gated republishing, log."""
import copy
import json
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, Range
from sensor_pkg.msg import barometer
from std_msgs.msg import String

from uav_supervisor.core import SupervisorCore
from uav_supervisor.strict_logger import StrictLogger


class DataClock(object):
    """Time for bags played without --clock: the newest plausible header stamp,
    carried forward by wall time when every stream goes quiet."""

    def __init__(self):
        self.stamp, self.wall = None, None

    def see(self, stamp):
        wall = time.time()
        # one corrupt stamp far in the future must not drag time along
        if self.stamp is None or self.stamp < stamp < self.stamp + 1.0 + 2.0 * (wall - self.wall):
            self.stamp, self.wall = stamp, wall

    def now(self):
        if self.stamp is None:
            return None
        idle = time.time() - self.wall
        return self.stamp + (idle if idle > 0.2 else 0.0)


class SupervisorNode(object):
    def __init__(self):
        cfg = rospy.get_param("~")
        self.lock = threading.Lock()
        source = cfg["time_source"]
        if source == "auto":
            source = "ros" if rospy.get_param("/use_sim_time", False) else "data"
        self.clock = DataClock() if source == "data" else None
        self.last_now = 0.0

        pub = lambda name, kind: rospy.Publisher("/supervisor/" + name, kind, queue_size=50)
        self.pub_status = pub("tracking_status", String)
        self.pub_health = pub("sensor_health", String)
        self.pub_calib = pub("calibration_state", String)
        self.pub_cov = pub("covariance", String)
        self.pub_odom = pub("gated_odometry", Odometry)
        self.pub_gps = pub("gated_gps", NavSatFix)
        self.pub_diag = pub("diagnostics", String)      # extra, not part of the contract

        self.log = StrictLogger(cfg["log_path"], cfg["bag_start"])
        self.core = SupervisorCore(cfg, self.emit)

        for topic, kind, handler in (
                ("/sensor/imu_1", Imu, lambda m, s, n: self.on_imu("imu_1", m, s, n)),
                ("/sensor/imu_2", Imu, lambda m, s, n: self.on_imu("imu_2", m, s, n)),
                ("/sensor/baro", barometer, lambda m, s, n: self.core.on_baro(s, n, m.pressure, m.altitude)),
                ("/sensor/lidar", Range, lambda m, s, n: self.core.on_lidar(s, n, m.range, m.min_range, m.max_range)),
                ("/odometry/local", Odometry, self.on_local),
                ("/odometry/enu", Odometry, lambda m, s, n: self.core.on_enu(s, n, *self.unpack(m))),
                ("/degraded/fix", NavSatFix, self.on_gps)):
            rospy.Subscriber(topic, kind, self.wrap(handler), queue_size=500, tcp_nodelay=True)
        rospy.loginfo("supervisor up, time source '%s', log %s", source, cfg["log_path"])

    # ---- time ---------------------------------------------------------------

    def now(self):
        """Never goes backwards; None until a clock is available."""
        t = self.clock.now() if self.clock else rospy.get_time()
        if not t:
            return None
        if t < self.last_now - 5.0:
            rospy.logwarn_throttle(5.0, "time jumped back, restart the node to replay a bag")
        self.last_now = max(t, self.last_now)
        return self.last_now

    def spin(self):
        """Keeps heartbeats and silence detection alive when no messages arrive."""
        while not rospy.is_shutdown():
            with self.lock:
                now = self.now()
                if now is not None:
                    self.core.step(now)
            time.sleep(0.01)

    # ---- inputs -------------------------------------------------------------

    def wrap(self, handler):
        def callback(msg):
            began = time.time()
            stamp = msg.header.stamp.to_sec()
            with self.lock:
                if self.clock:
                    self.clock.see(stamp)
                now = self.now()
                if now is None:
                    return
                # /clock ticks at 100 Hz, so it can trail the newest stamp slightly
                now = self.last_now = max(now, stamp) if stamp - now < 0.05 else now
                self.core.step(now)
                handler(msg, stamp, now)
                self.core.proc_ms = max(self.core.proc_ms, 1e3 * (time.time() - began))
        return callback

    def on_imu(self, name, m, stamp, now):
        q, w, a = m.orientation, m.angular_velocity, m.linear_acceleration
        self.core.on_imu(name, stamp, now, (q.x, q.y, q.z, q.w), (w.x, w.y, w.z), (a.x, a.y, a.z))

    @staticmethod
    def unpack(m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        return (p.x, p.y, p.z), (q.x, q.y, q.z, q.w), (v.x, v.y, v.z)

    def on_local(self, m, stamp, now):
        if not self.core.on_local(stamp, now, *self.unpack(m)):
            return
        out, cov = copy.deepcopy(m), self.core.cov.value
        pose, twist = [0.0] * 36, [0.0] * 36
        pose[0], pose[7], pose[14] = self.core.cov.local_frame_position_var()
        pose[21] = pose[28] = pose[35] = cov["yaw_var"]
        twist[0], twist[7], twist[14] = cov["vel_var_xyz"]
        twist[21] = twist[28] = twist[35] = cov["yaw_var"]
        out.pose.covariance, out.twist.covariance = pose, twist
        self.pub_odom.publish(out)

    def on_gps(self, m, stamp, now):
        if not self.core.on_gps(stamp, now, m.status.status, m.latitude, m.longitude, m.altitude):
            return
        out = copy.deepcopy(m)
        s = self.core.cfg["covariance"]["sigma_gps_m"]
        out.position_covariance = [s * s, 0, 0, 0, s * s, 0, 0, 0, (1.5 * s) ** 2]
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub_gps.publish(out)

    # ---- outputs ------------------------------------------------------------

    def emit(self, record, diagnostics):
        line = self.log.write(record)
        if line is None:
            return
        text = lambda key: String(json.dumps(line[key], allow_nan=False))
        self.pub_status.publish(String(line["tracking_status"]))
        self.pub_health.publish(text("sensor_health"))
        self.pub_calib.publish(text("calibration_state"))
        self.pub_cov.publish(text("covariance"))
        self.pub_diag.publish(String(json.dumps(diagnostics)))
        if line["event_type"] == "TRANSITION":
            rospy.loginfo("t=%.2f %s %s", line["rel_t"], line["tracking_status"],
                          {k: v for k, v in line["sensor_health"].items() if v != "HEALTHY"})


if __name__ == "__main__":
    rospy.init_node("uav_supervisor")
    node = SupervisorNode()
    try:
        node.spin()
    finally:
        node.log.close()
