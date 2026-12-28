#!/usr/bin/env python3
"""check_topics.py recorded_outputs.bag supervisor_log.jsonl
Every recorded status message must match the log, and all six topics must exist."""
import json
import sys
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

store = get_typestore(Stores.ROS1_NOETIC)
got = {}
with Reader(Path(sys.argv[1])) as r:
    for c, _, raw in r.messages():
        got.setdefault((c.topic, c.msgtype), []).append(store.deserialize_ros1(raw, c.msgtype))
for (topic, kind), v in sorted(got.items()):
    print("%-32s %-28s %d" % (topic, kind, len(v)))
log = [json.loads(l) for l in open(sys.argv[2])]
want = {"tracking_status": "std_msgs/msg/String", "sensor_health": "std_msgs/msg/String", "calibration_state": "std_msgs/msg/String",
        "covariance": "std_msgs/msg/String", "gated_odometry": "nav_msgs/msg/Odometry", "gated_gps": "sensor_msgs/msg/NavSatFix"}
for name, kind in want.items():
    msgs = got.get(("/supervisor/" + name, kind))
    assert msgs, "missing " + name
    if "String" in kind:
        seen = [m.data if name == "tracking_status" else json.loads(m.data) for m in msgs]
        logged = [r[name] for r in log]
        # recording may start late or stop early, never differ in between
        ok = any(logged[k:k + len(seen)] == seen for k in range(len(logged) - len(seen) + 1))
        print("%-20s %s the log (%d of %d lines)" % (name, "matches" if ok else "DIFFERS FROM", len(seen), len(logged)))
