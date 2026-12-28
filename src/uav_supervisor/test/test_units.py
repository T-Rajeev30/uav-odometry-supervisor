"""Latch, state machine, history, covariance and log format in isolation."""
import json
import math

import pytest

import sim
from uav_supervisor.covariance import CovarianceModel, inflate
from uav_supervisor.health import BAD, OK, WARN, HealthLatch
from uav_supervisor.math_utils import History, confidence, quat_to_rpy, wrap
from uav_supervisor.state_machine import TrackingStateMachine
from uav_supervisor.strict_logger import StrictLogger, validate_line


def test_latch_needs_time_and_samples():
    latch = HealthLatch(fault_n=3, recover_s=1.0, recover_n=5)
    latch.update(0.0, OK)
    assert (latch.level, latch.trusted) == ("DEGRADED", False)
    latch.update(5.0, OK)                       # enough time, too few samples
    assert not latch.trusted
    for i in range(5):
        latch.update(5.1 + 0.1 * i, OK)
    assert (latch.level, latch.trusted) == ("HEALTHY", True)
    latch.update(6.0, WARN)
    assert (latch.level, latch.trusted) == ("DEGRADED", True)
    for i in range(3):
        latch.update(6.1 + 0.1 * i, BAD)
    assert (latch.level, latch.trusted) == ("FAULTY", False)


def run_fsm(steps):
    """steps: (duration, ready, localised, impaired) at 50 Hz -> visited states."""
    fsm, t, seen = TrackingStateMachine(sim.config()), 0.0, []
    for duration, ready, localised, impaired in steps:
        for _ in range(int(duration * 50)):
            state = fsm.update(t, ready, localised, impaired)
            if not seen or seen[-1] != state:
                seen.append(state)
            t += 0.02
    return seen


def test_state_machine_full_cycle():
    good, gone = (10, True, True, False), (5, False, False, True)
    assert run_fsm([(1, False, False, True), good, gone, good]) == [
        "INITIALIZING", "TRACKING", "DEGRADED", "LOST", "DEGRADED", "TRACKING"]


def test_state_machine_does_not_flicker():
    noise = [(0.5, True, True, i % 2 == 0) for i in range(40)]
    assert run_fsm([(3, True, True, False)] + noise) == ["INITIALIZING", "TRACKING", "DEGRADED"]
    assert run_fsm([(1, True, True, False), (0.1, False, True, True)] * 5) == ["INITIALIZING"]


def test_history_interpolates_and_refuses_gaps():
    h = History(5.0, 0.2)
    h.add(0.0, (0.0,)); h.add(0.1, (1.0,)); h.add(1.0, (9.0,))
    assert h.at(0.05)[0] == pytest.approx(0.5)
    assert h.at(0.5) is None and h.at(1.1) == (9.0,) and h.at(1.5) is None and h.at(-1) is None


def test_math():
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert quat_to_rpy(sim.quat(0.7))[2] == pytest.approx(0.7)
    assert [confidence(r, 2.0) for r in (0.5, 1.5, 3.0)] == [1.0, 0.5, 0.0]
    assert inflate(1, 1) == 1 and inflate(0) == 4


def covariance(**change):
    model = CovarianceModel(sim.config()["covariance"] and sim.config())
    args = dict(speed=7.0, vel_residual=0.1, odom_trusted=2, baro_ok=1, gps_ok=1, lidar_ok=1, yaw_spread=0.0,
                n_yaw=3, score={k: 1.0 for k in ("odom_local", "odom_enu", "gps", "baro", "heading_1", "heading_2")})
    model.on_gps()
    for i in range(50):
        model.update(0.1 * i, **args)
    args.update(change)
    for i in range(50, 100):
        out = model.update(0.1 * i, **args)
    return out


def test_covariance_reacts_to_each_loss():
    base = covariance()
    assert covariance(baro_ok=0)["pos_var_xyz"][2] > base["pos_var_xyz"][2]
    lost = covariance(odom_trusted=0, speed=None)
    assert lost["pos_var_xyz"][0] > 5 * base["pos_var_xyz"][0]
    assert lost["vel_var_xyz"][0] > 5 * base["vel_var_xyz"][0]
    assert covariance(yaw_spread=0.3)["yaw_var"] > base["yaw_var"]


def test_log_is_strictly_valid(tmp_path):
    path = str(tmp_path / "log.jsonl")
    log = StrictLogger(path, 0.0)
    for r in sim.Flight(12).records:
        r.pop("diag")
        log.write(r)
    log.close()
    last, beats = 0.0, []
    for line in open(path):
        r = validate_line(line, last, 0.0)
        last = r["stamp"]
        if r["event_type"] == "HEARTBEAT":
            beats.append(r["stamp"])
    assert all(b - a == pytest.approx(0.1, abs=1e-6) for a, b in zip(beats, beats[1:]))


@pytest.mark.parametrize("edit", [{"extra": 1}, {"stamp": float("nan")}, {"tracking_status": "OK"}, {"proc_latency_ms": -1}])
def test_validator_rejects(edit):
    r = dict(sim.Flight(1).records[-1]); r.pop("diag")
    r["rel_t"] = r["stamp"]
    validate_line(json.dumps(r) + "\n", 0.0, 0.0)
    with pytest.raises(ValueError):
        validate_line(json.dumps(dict(r, **edit)) + "\n", 0.0, 0.0)
