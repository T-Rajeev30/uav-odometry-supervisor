#!/usr/bin/env python3
"""Feed a bag through the core in arrival order, without ROS (needs `pip install rosbags`).
Development aid only: the node itself never opens a bag.

    replay_offline.py supervisor.bag out.jsonl [out.diag.jsonl]
"""
import json
import os
import sys
from pathlib import Path

import yaml
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..", "src", "uav_supervisor")
sys.path.insert(0, os.path.join(PKG, "src"))
from uav_supervisor.core import SupervisorCore          # noqa: E402
from uav_supervisor.strict_logger import StrictLogger   # noqa: E402

TOPICS = ["/sensor/imu_1", "/sensor/imu_2", "/sensor/baro", "/sensor/lidar",
          "/odometry/local", "/odometry/enu", "/degraded/fix"]


def main(bag, out, diag=None):
    cfg = yaml.safe_load(open(os.path.join(PKG, "config", "supervisor.yaml")))
    log = StrictLogger(out, cfg["bag_start"])
    side = open(diag, "w") if diag else None

    def emit(record, extra):
        line = log.write(record)
        if side and line:
            side.write(json.dumps(dict(extra, rel_t=line["rel_t"])) + "\n")

    core = SupervisorCore(cfg, emit)
    store = get_typestore(Stores.ROS1_NOETIC)
    xyz = lambda v: (v.x, v.y, v.z)
    xyzw = lambda v: (v.x, v.y, v.z, v.w)
    with Reader(Path(bag)) as reader:
        conns = [c for c in reader.connections if c.topic in TOPICS]
        for c in conns:
            if c.msgtype not in store.fielddefs:
                store.register(get_types_from_msg(getattr(c.msgdef, "data", c.msgdef), c.msgtype))
        core.step(reader.start_time * 1e-9)
        for c, t, raw in reader.messages(connections=conns):
            m, now = store.deserialize_ros1(raw, c.msgtype), t * 1e-9
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            core.step(now)
            if c.topic in ("/sensor/imu_1", "/sensor/imu_2"):
                core.on_imu(c.topic[8:], stamp, now, xyzw(m.orientation), xyz(m.angular_velocity), xyz(m.linear_acceleration))
            elif c.topic == "/sensor/baro":
                core.on_baro(stamp, now, m.pressure, m.altitude)
            elif c.topic == "/sensor/lidar":
                core.on_lidar(stamp, now, m.range, m.min_range, m.max_range)
            elif c.topic == "/degraded/fix":
                core.on_gps(stamp, now, m.status.status, m.latitude, m.longitude, m.altitude)
            else:
                f = core.on_local if c.topic.endswith("local") else core.on_enu
                f(stamp, now, xyz(m.pose.pose.position), xyzw(m.pose.pose.orientation), xyz(m.twist.twist.linear))
    log.close()


if __name__ == "__main__":
    main(*sys.argv[1:])
