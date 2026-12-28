#!/usr/bin/env python3
"""Score a supervisor log against the bag's ground truth. Offline only.

    evaluate.py supervisor.bag supervisor_log.jsonl

No other script reads ground truth. The replay page only shows it as a comparison path.
"""
import os
import sys
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "uav_supervisor", "src"))
from uav_supervisor.strict_logger import validate_line   # noqa: E402

START = 1792135352.109237
# Fault windows read off the raw streams (see docs/thresholds.md).
FAULTS = [("lidar", 54.0, 64.0, "dropout"), ("imu_1", 140.3, 155.2, "compass ramp 3.5 deg/s"),
          ("odom_local", 230.8, 240.9, "dropout"), ("imu_1", 277.8, 282.8, "noise burst"),
          ("imu_1", 282.8, 287.8, "dropout"), ("gps", 358.0, 366.4, "signal loss"),
          ("odom_enu", 408.7, 418.7, "dropout"), ("gps", 458.6, 460.1, "2 fixes 59 m off"),
          ("imu_1", 503.2, 515.2, "shock, 50 deg yaw step"), ("odom_local", 503.3, 508.4, "runaway"),
          ("odom_local", 508.4, 513.4, "frozen at origin"), ("baro", 546.9, 551.8, "garbage"),
          ("baro", 551.8, 556.9, "dropout"), ("gps", 718.1, 752.0, "signal loss, landing"),
          ("odom_local", 749.2, 752.0, "stream ends")]


def load(bag):
    store, out = get_typestore(Stores.ROS1_NOETIC), {}
    topics = {"/ground_truth/enu": "gt", "/odometry/local": "local", "/odometry/enu": "enu", "/degraded/fix": "gps",
              "/ground_truth/fix": "gtfix"}
    with Reader(Path(bag)) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in topics]):
            m = store.deserialize_ros1(raw, c.msgtype)
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - START
            if hasattr(m, "latitude"):
                row = (stamp, m.longitude, m.latitude, m.altitude)
            else:
                p, v = m.pose.pose.position, m.twist.twist.linear
                row = (stamp, p.x, p.y, p.z, v.x, v.y, v.z)
            out.setdefault(topics[c.topic], []).append(row)
    return {k: np.array(v) for k, v in out.items()}


def main(bag, path):
    log, last = [], 0.0
    with open(path, encoding="utf-8", newline="") as f:
        for i, line in enumerate(f, 1):
            try:
                log.append(validate_line(line, last, START))
            except ValueError as e:
                sys.exit("INVALID line %d: %s" % (i, e))
            last = log[-1]["stamp"]
    t = np.array([r["rel_t"] for r in log])
    beats = np.array([r["rel_t"] for r in log if r["event_type"] == "HEARTBEAT"])
    print("schema: %d lines valid, heartbeat period %.3f..%.3f s, proc latency max %.2f ms" % (
        len(log), np.diff(beats).min(), np.diff(beats).max(), max(r["proc_latency_ms"] for r in log)))

    print("\n%-11s %-24s %7s %9s %9s" % ("stream", "fault", "start", "detected", "cleared"))
    explained = {}
    for s, a, b, what in FAULTS:
        level = [r["sensor_health"][s] for r in log]
        hit = next((x for x, l in zip(t, level) if a <= x and l != "HEALTHY"), None)
        clear = next((x for x, l in zip(t, level) if x >= b and l == "HEALTHY"), None)
        explained.setdefault(s, []).append((a, clear or 1e9))
        before = [l for x, l in zip(t, level) if x < a][-1]
        found = ("MISSED" if hit is None or hit > b + 1 else
                 "already" if before != "HEALTHY" else "+%.2f s" % (hit - a))
        print("%-11s %-24s %7.1f %9s %9s" % (s, what, a, found,
                                            "-" if clear is None else "+%.2f s" % (clear - b)))
    print("\nunhealthy outside those windows (after start-up):")
    fly = [r for r in log if r["rel_t"] > 34 and r["event_type"] == "HEARTBEAT"]
    for s in fly[0]["sensor_health"]:
        ts = [r["rel_t"] for r in fly if r["sensor_health"][s] != "HEALTHY"
              and not any(a <= r["rel_t"] <= b for a, b in explained.get(s, []))]
        if ts:
            print("  %-11s %5.1f s, between %.1f and %.1f" % (s, 0.1 * len(ts), ts[0], ts[-1]))
    states = [r["tracking_status"] for r in log]
    changes = [(t[i], states[i]) for i in range(len(log)) if i == 0 or states[i] != states[i - 1]]
    dwell = np.diff([c[0] for c in changes])
    print("\n%d state changes, shortest dwell %.2f s" % (len(changes) - 1, dwell.min()))
    print("  " + "  ".join("%.1f:%s" % c for c in changes))

    d = load(bag)
    at = lambda k, x, c: np.interp(x, d[k][:, 0], d[k][:, c])
    # Speed is frame independent, so it shows contamination of the gated stream directly.
    lx = d["local"][:, 0]
    err = np.abs(np.hypot(d["local"][:, 4], d["local"][:, 5]) - np.hypot(at("enu", lx, 4), at("enu", lx, 5)))
    gate = np.array([log[i]["gated_odometry_active"] for i in np.clip(np.searchsorted(t, lx + 0.12), 0, len(t) - 1)])
    in_dropout = (lx > 408.6) & (lx < 418.8) | (lx < d["enu"][0, 0])
    print("\nlocal speed vs ENU speed: gate open max %.2f m/s, gate closed max %.2f m/s" % (
        err[gate & ~in_dropout].max(), err[~gate & ~in_dropout].max()))
    k = 6378137.0 * np.cos(np.radians(13.17)) * np.pi / 180, 6356752.0 * np.pi / 180
    g = d["gps"]
    ge = np.hypot((g[:, 1] - at("gtfix", g[:, 0], 1)) * k[0], (g[:, 2] - at("gtfix", g[:, 0], 2)) * k[1])
    ok = np.array([log[min(np.searchsorted(t, x + 0.021), len(t) - 1)]["gated_gps_active"] for x in g[:, 0]])
    print("GPS error vs truth: forwarded max %.1f m (n=%d), rejected max %.1f m (n=%d)" % (
        ge[ok].max(), ok.sum(), ge[~ok].max(), (~ok).sum()))

    # Is the position variance honest? Best estimate = last forwarded fix + ENU motion since.
    good, z = g[ok], []
    for r in fly:
        x = r["rel_t"]
        i = np.searchsorted(good[:, 0], x) - 1
        if i < 0 or 408.6 < x < 418.8:
            continue
        x0 = good[i, 0]
        e = [(good[i, c] - at("gtfix", x, c)) * k[c - 1] + at("enu", x, c) - at("enu", x0, c) for c in (1, 2)]
        z += [e[0] / r["covariance"]["pos_var_xyz"][0] ** .5, e[1] / r["covariance"]["pos_var_xyz"][1] ** .5]
    z = np.abs(z)
    print("position error / sigma per axis: rms %.2f, within 1 sigma %.0f%%, within 3 sigma %.1f%% (n=%d)" % (
        np.sqrt((z ** 2).mean()), 100 * (z < 1).mean(), 100 * (z < 3).mean(), len(z)))


if __name__ == "__main__":
    main(*sys.argv[1:])
