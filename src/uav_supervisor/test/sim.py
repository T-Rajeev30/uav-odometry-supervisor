"""Synthetic flight for tests: straight and level at 7 m/s, all streams at bag rates.
A test changes messages through `hook(topic, t, msg)`, returning None to drop one."""
import heapq
import math
import os
import random
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
from uav_supervisor.core import SupervisorCore    # noqa: E402

LAT0, LON0 = 13.17, 77.46
PERIOD = {"imu_1": 1 / 300., "imu_2": 0.02, "baro": 0.22, "lidar": 1 / 180., "local": 0.1, "enu": 0.02, "gps": 1.4}
DELAY = {"local": 0.1, "baro": 0.2, "enu": 0.004}
FRAME_YAW = 0.8            # local frame is rotated against ENU, as in the bag


def config():
    with open(os.path.join(HERE, "..", "config", "supervisor.yaml")) as f:
        return yaml.safe_load(f)


def quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def message(topic, t, rnd):
    x, z, v, yaw = 7.0 * t, 30.0, 7.0, 0.3
    n = lambda s: rnd.gauss(0, s)
    if topic.startswith("imu"):
        return {"q": quat(yaw + n(.003)), "w": (n(.02), n(.02), n(.02)), "a": (n(.1), n(.1), 9.807 + n(.1))}
    if topic == "baro":
        alt = 900 + z + n(.2)
        return {"alt": alt, "p": 1013.25 * (1 - alt / 44330.) ** (1 / .1903)}
    if topic == "lidar":
        return {"range": z + n(.05)}
    if topic == "gps":
        return {"status": 0, "lat": LAT0 + n(.5) / 110576., "lon": LON0 + (x + n(.5)) / (111319.5 * math.cos(math.radians(LAT0))), "alt": 900 + z}
    if topic == "enu":
        return {"p": (x, 0.0, z), "q": quat(yaw), "v": (v + n(.02), n(.02), n(.02))}
    c, s = math.cos(-FRAME_YAW), math.sin(-FRAME_YAW)
    return {"p": (x * c, x * s, z), "q": quat(yaw - FRAME_YAW), "v": (v * c + n(.03), v * s + n(.03), n(.03))}


class Flight(object):
    """Runs the core for `duration` seconds and keeps every record and forwarded message."""

    def __init__(self, duration, hook=None, seed=1):
        self.records, self.forwarded = [], []
        self.core = SupervisorCore(config(), lambda r, d: self.records.append(dict(r, diag=d)))
        rnd, queue = random.Random(seed), []
        for topic in sorted(PERIOD):
            heapq.heappush(queue, (0.0, topic))
        pending, self.core_t = [], 0.0
        k = 0
        while queue:
            stamp, topic = heapq.heappop(queue)
            if stamp + PERIOD[topic] < duration:
                heapq.heappush(queue, (stamp + PERIOD[topic], topic))
            msg = message(topic, stamp, rnd)
            msg["delay"] = DELAY.get(topic, 0.001)
            if hook:
                msg = hook(topic, stamp, msg)
            if msg is not None:
                k += 1
                heapq.heappush(pending, (stamp + msg["delay"], k, topic, stamp, msg))
            while pending and pending[0][0] <= (queue[0][0] if queue else 1e9):
                self.deliver(*heapq.heappop(pending))
        self.core.step(duration)

    def deliver(self, now, _, topic, stamp, m):
        c = self.core
        c.step(now)
        if topic.startswith("imu"):
            c.on_imu(topic, stamp, now, m["q"], m["w"], m["a"])
        elif topic == "baro":
            c.on_baro(stamp, now, m["p"], m["alt"])
        elif topic == "lidar":
            c.on_lidar(stamp, now, m["range"], 0.04, 100.0)
        elif topic == "gps":
            if c.on_gps(stamp, now, m["status"], m["lat"], m["lon"], m["alt"]):
                self.forwarded.append(("gps", stamp, m))
        elif topic == "enu":
            c.on_enu(stamp, now, m["p"], m["q"], m["v"])
        elif c.on_local(stamp, now, m["p"], m["q"], m["v"]):
            self.forwarded.append(("local", stamp, m))

    def at(self, t):
        return [r for r in self.records if r["stamp"] <= t][-1]

    def states(self, t0=0.0):
        """Tracking states visited from t0 on, without repeats."""
        out = []
        for r in self.records:
            if r["stamp"] >= t0 and (not out or out[-1] != r["tracking_status"]):
                out.append(r["tracking_status"])
        return out

    def levels(self, name, t0, t1):
        return {r["sensor_health"][name] for r in self.records if t0 <= r["stamp"] <= t1}

    def sent(self, kind, t0, t1):
        return [m for k, s, m in self.forwarded if k == kind and t0 <= s < t1]
