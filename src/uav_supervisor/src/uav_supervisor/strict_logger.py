"""JSONL log in the format of the submission spec, and a validator for it."""
import json
import math

LEVELS = {"HEALTHY", "DEGRADED", "FAULTY", "DEAD"}
KEYS = ["stamp", "rel_t", "event_type", "tracking_status", "sensor_health", "calibration_state",
        "covariance", "gated_odometry_active", "gated_gps_active", "proc_latency_ms"]


class StrictLogger(object):
    def __init__(self, path, bag_start):
        self.f = open(path, "w", encoding="utf-8", newline="\n")
        self.bag_start, self.last = bag_start, None

    def write(self, record):
        stamp = round(record["stamp"], 6)
        if stamp < self.bag_start or (self.last is not None and stamp < self.last):
            return None
        self.last = stamp
        out = dict(record, stamp=stamp, rel_t=round(stamp - self.bag_start, 6),
                   proc_latency_ms=round(record["proc_latency_ms"], 4))
        out = {k: out[k] for k in KEYS}
        self.f.write(json.dumps(out, allow_nan=False) + "\n")
        self.f.flush()
        return out

    def close(self):
        self.f.close()


def validate_line(line, previous_stamp, bag_start):
    """Returns the parsed record or raises ValueError."""
    def need(cond, msg):
        if not cond:
            raise ValueError(msg)

    def number(x, low):
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) and x >= low

    def reject(c):
        raise ValueError("non-finite " + c)

    need(line.endswith("\n"), "line not terminated")
    r = json.loads(line, parse_constant=reject)
    need(set(r) == set(KEYS), "keys")
    need(number(r["stamp"], 0) and r["stamp"] >= previous_stamp, "stamp")
    need(number(r["rel_t"], 0) and abs(r["rel_t"] - (r["stamp"] - bag_start)) < 1e-5, "rel_t")
    need(r["event_type"] in ("HEARTBEAT", "TRANSITION"), "event_type")
    need(r["tracking_status"] in ("INITIALIZING", "TRACKING", "DEGRADED", "LOST"), "tracking_status")
    need(set(r["sensor_health"]) == {"imu_1", "imu_2", "baro", "lidar", "odom_local", "odom_enu", "gps"}, "sensors")
    need(set(r["sensor_health"].values()) <= LEVELS, "health level")
    c = r["calibration_state"]
    need(set(c) == {"imu_1_extrinsic_shifted", "imu_bias_healthy", "overall_status"}, "calibration keys")
    need(type(c["imu_1_extrinsic_shifted"]) is bool and type(c["imu_bias_healthy"]) is bool, "calibration bool")
    need(c["overall_status"] in ("NOMINAL", "SHIFTED", "DEGRADED"), "calibration status")
    v = r["covariance"]
    need(set(v) == {"pos_var_xyz", "vel_var_xyz", "yaw_var"}, "covariance keys")
    need(len(v["pos_var_xyz"]) == 3 and len(v["vel_var_xyz"]) == 3, "covariance size")
    need(all(number(x, 1e-12) for x in v["pos_var_xyz"] + v["vel_var_xyz"] + [v["yaw_var"]]), "variance")
    need(type(r["gated_odometry_active"]) is bool and type(r["gated_gps_active"]) is bool, "gate bool")
    need(number(r["proc_latency_ms"], 0), "proc_latency_ms")
    return r
