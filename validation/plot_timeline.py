#!/usr/bin/env python3
"""plot_timeline.py supervisor_log.jsonl out.png"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt     # noqa: E402
import numpy as np                  # noqa: E402

COLOR = {"HEALTHY": "#cfe9d1", "TRACKING": "#cfe9d1", "NOMINAL": "#cfe9d1", "DEGRADED": "#f0b840", "FAULTY": "#cc4b3e",
         "LOST": "#cc4b3e", "SHIFTED": "#7d6bb0", "DEAD": "#333333", "INITIALIZING": "#c4c4c4"}
ROWS = ["imu_1", "imu_2", "baro", "lidar", "odom_enu", "odom_local", "gps"]

log = [json.loads(l) for l in open(sys.argv[1])]
t = np.array([r["rel_t"] for r in log])
fig, (a, b) = plt.subplots(2, 1, figsize=(15, 7), sharex=True, gridspec_kw={"height_ratios": [3, 1.3]})
rows = [("tracking_status", [r["tracking_status"] for r in log]),
        ("calibration", [r["calibration_state"]["overall_status"] for r in log])]
rows += [(n, [r["sensor_health"][n] for r in log]) for n in ROWS]
rows += [("odometry gate", ["HEALTHY" if r["gated_odometry_active"] else "DEAD" for r in log]),
         ("gps gate", ["HEALTHY" if r["gated_gps_active"] else "DEAD" for r in log])]
for y, (name, v) in enumerate(rows):
    start = 0
    for i in range(1, len(v) + 1):
        if i == len(v) or v[i] != v[start]:
            end = t[i] if i < len(v) else t[-1]
            a.barh(y, end - t[start], left=t[start], height=0.8, color=COLOR[v[start]])
            start = i
a.set_yticks(range(len(rows)))
a.set_yticklabels([n for n, _ in rows])
a.invert_yaxis()
names = [("healthy / open", "HEALTHY"), ("degraded", "DEGRADED"), ("faulty / lost", "FAULTY"), ("dead / closed", "DEAD"),
         ("extrinsic shifted", "SHIFTED"), ("initializing", "INITIALIZING")]
a.legend([plt.Rectangle((0, 0), 1, 1, color=COLOR[c]) for _, c in names], [n for n, _ in names],
         ncol=6, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False)
for key, label, i in (("pos_var_xyz", "position x, y (m)", 0), ("pos_var_xyz", "position z (m)", 2), ("vel_var_xyz", "velocity (m/s)", 0)):
    b.plot(t, [r["covariance"][key][i] ** .5 for r in log], lw=1, label=label)
b.set_yscale("log"); b.set_ylabel("1 sigma"); b.set_xlabel("bag time (s)"); b.grid(alpha=.3)
b.legend(ncol=3, loc="upper right", frameon=False); b.set_xlim(0, t[-1]); b.set_xticks(range(0, 760, 50))
plt.tight_layout(); plt.savefig(sys.argv[2], dpi=90)
