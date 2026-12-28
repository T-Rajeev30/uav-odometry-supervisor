"""One test per failure scenario, on synthetic data through the real core.
Faults start at t=20 unless stated otherwise."""
import math
import random

from sim import Flight, quat

T0 = 20.0
OTHERS = ("imu_1", "imu_2", "baro", "lidar", "odom_local", "odom_enu", "gps")


def between(t, a, b):
    return a <= t < b


def only_affects(flight, *names):
    """Failure isolation: every other stream stays HEALTHY after start-up."""
    for n in OTHERS:
        if n not in names:
            assert flight.levels(n, 15.0, 1e9) == {"HEALTHY"}, n


def drop(topic, a, b):
    return lambda k, t, m: None if k == topic and between(t, a, b) else m


def test_normal_flight_reaches_tracking_and_stays():
    f = Flight(40)
    assert f.states() == ["INITIALIZING", "TRACKING"]
    only_affects(f)
    assert f.at(39)["gated_odometry_active"] and f.at(39)["gated_gps_active"]


def test_missing_imu():
    f = Flight(40, drop("imu_1", T0, 25))
    assert f.at(20.5)["sensor_health"]["imu_1"] == "DEAD"
    assert f.states(15) == ["TRACKING", "DEGRADED", "TRACKING"]
    assert f.at(22)["gated_odometry_active"]
    only_affects(f, "imu_1")


def test_imu_noise_burst():
    rnd = random.Random(3)

    def hook(k, t, m):
        if k == "imu_1" and between(t, T0, 25):
            m["a"] = tuple(rnd.uniform(-150, 150) for _ in range(3))
            m["w"] = tuple(rnd.uniform(-40, 40) for _ in range(3))
        return m
    f = Flight(40, hook)
    assert f.at(20.5)["sensor_health"]["imu_1"] == "FAULTY"
    assert not f.at(30)["calibration_state"]["imu_1_extrinsic_shifted"]
    only_affects(f, "imu_1")


def yaw_fault(name, offset):
    def hook(k, t, m):
        if k == name and between(t, T0, 35):
            m["q"] = quat(0.3 + math.radians(offset(t - T0)))
        return m
    return hook


def test_compass_ramp_blames_the_right_imu():
    for name in ("imu_1", "imu_2"):
        f = Flight(50, yaw_fault(name, lambda s: 3.5 * s))
        assert f.at(22.5)["sensor_health"][name] == "FAULTY"
        assert f.at(49)["sensor_health"][name] == "HEALTHY"
        only_affects(f, name)


def test_compass_step():
    f = Flight(50, yaw_fault("imu_1", lambda s: 50.0))
    assert f.at(20.5)["sensor_health"]["imu_1"] == "FAULTY"
    assert f.at(20.5)["covariance"]["yaw_var"] > f.at(19)["covariance"]["yaw_var"]
    only_affects(f, "imu_1")


def gps_offset(a, b, metres=60.0):
    def hook(k, t, m):
        if k == "gps" and between(t, a, b):
            m["lat"] += metres / 110576.0
        return m
    return hook


def test_single_gps_jump_is_dropped_without_changing_state():
    f = Flight(40, gps_offset(20.5, 21.5))
    assert "FAULTY" not in f.levels("gps", 15, 40)
    assert f.states(15) == ["TRACKING"]
    assert not [m for m in f.sent("gps", 20, 22) if m["lat"] > 13.1703]


def test_consecutive_bad_fixes_degrade_and_never_leak():
    f = Flight(45, gps_offset(20.5, 25))
    assert f.at(24)["sensor_health"]["gps"] == "FAULTY"
    assert f.states(15) == ["TRACKING", "DEGRADED", "TRACKING"]
    assert not f.at(24)["gated_gps_active"]
    assert all(m["lat"] < 13.1703 for m in f.sent("gps", 0, 45))
    only_affects(f, "gps")


def test_gps_dropout_grows_covariance():
    f = Flight(60, drop("gps", T0, 40))
    assert f.at(26)["sensor_health"]["gps"] == "DEAD"
    assert f.at(38)["covariance"]["pos_var_xyz"][0] > f.at(27)["covariance"]["pos_var_xyz"][0]
    assert f.states(15) == ["TRACKING", "DEGRADED", "TRACKING"]


def test_baro_garbage_and_wind():
    rnd = random.Random(5)

    def garbage(k, t, m):
        if k == "baro" and between(t, T0, 25):
            m["p"] = rnd.uniform(300, 1700)
        return m
    f = Flight(40, garbage)
    assert f.at(21)["sensor_health"]["baro"] == "FAULTY"
    only_affects(f, "baro")

    def gust(k, t, m):                          # pressure and altitude agree, both wrong
        if k == "baro" and between(t, T0, 22):
            m["alt"] += 7.0 * (t - T0) / 2
            m["p"] = 1013.25 * (1 - m["alt"] / 44330.) ** (1 / .1903)
        return m
    f = Flight(40, gust)
    assert "DEGRADED" in f.levels("baro", 20, 25)
    only_affects(f, "baro")


def test_lidar_terrain_dropout_and_missing_echo():
    def terrain(k, t, m):
        if k == "lidar" and between(t, T0, 26) and int(t * 2) % 2:
            m["range"] -= 8.0
        return m
    f = Flight(40, terrain)
    assert "DEGRADED" in f.levels("lidar", 20, 26)
    assert f.states(15) == ["TRACKING"]         # rough ground is not a broken sensor
    only_affects(f, "lidar")

    f = Flight(40, drop("lidar", T0, 25))
    assert f.at(21)["sensor_health"]["lidar"] == "DEAD"

    def no_echo(k, t, m):
        if k == "lidar" and between(t, T0, 25):
            m["range"] = -1.0
        return m
    f = Flight(40, no_echo)                     # ground height unknown to the test flight:
    assert f.at(21)["sensor_health"]["lidar"] == "FAULTY"


def runaway(k, t, m):
    """The bag's fault: local accelerates sideways, then freezes at the origin."""
    if k == "local" and between(t, T0, 25):
        s = t - T0
        p, v = m["p"], m["v"]
        m["p"] = (p[0], p[1] + 1.0 * s + 2.5 * s * s, p[2])
        m["v"] = (v[0], v[1] + 1.0 + 5.0 * s, v[2])
    elif k == "local" and between(t, 25, 30):
        m["p"], m["v"] = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    return m


def test_odometry_runaway_is_gated_and_goes_lost():
    f = Flight(50, runaway)
    assert f.states(15) == ["TRACKING", "DEGRADED", "LOST", "DEGRADED", "TRACKING"]
    assert f.at(24)["sensor_health"]["odom_local"] == "FAULTY"
    assert not f.sent("local", 21.0, 32.5)
    only_affects(f, "odom_local")


def test_enu_runaway_blames_enu():
    def hook(k, t, m):
        if k == "enu" and between(t, T0, 25):
            s = t - T0
            m["p"] = (m["p"][0], 2.5 * s * s, m["p"][2])
            m["v"] = (m["v"][0], 5.0 * s, m["v"][2])
        return m
    f = Flight(45, hook)
    assert f.at(23)["sensor_health"]["odom_enu"] == "FAULTY"
    assert f.at(23)["gated_odometry_active"]
    only_affects(f, "odom_enu")


def test_local_dropout_lost_and_recovery_is_not_instant():
    f = Flight(50, drop("local", T0, 30))
    assert f.states(15) == ["TRACKING", "DEGRADED", "LOST", "DEGRADED", "TRACKING"]
    assert not f.at(32)["gated_odometry_active"]
    assert f.sent("local", 36, 37)


def test_return_in_a_different_frame_needs_longer_probation():
    def hook(k, t, m):
        if k == "local" and t >= T0:
            if t < 25:
                return None
            m["p"] = (m["p"][0] + 80.0, m["p"][1], m["p"][2])
        return m
    f = Flight(60, hook)
    assert not f.at(34)["gated_odometry_active"]
    assert f.at(59)["gated_odometry_active"]


def test_one_good_message_does_not_restore_trust():
    def hook(k, t, m):
        if k == "local" and between(t, T0, 35) and not between(t, 28.0, 28.1):
            return None
        return m
    f = Flight(45, hook)
    assert f.states(24)[0] == "LOST"
    assert {r["tracking_status"] for r in f.records if 24 < r["stamp"] < 35} == {"LOST"}
    assert not f.sent("local", 21, 37)


def test_high_latency_and_dropped_frames():
    def late(k, t, m):
        if k == "local" and between(t, T0, 26):
            m["delay"] = 0.45
        return m
    f = Flight(45, late)
    assert "DEGRADED" in f.levels("odom_local", 20, 27)
    assert f.at(44)["sensor_health"]["odom_local"] == "HEALTHY"

    rnd = random.Random(7)

    def throttled(k, t, m):
        return None if k == "local" and between(t, T0, 28) and rnd.random() < 0.6 else m
    f = Flight(45, throttled)
    assert "DEGRADED" in f.levels("odom_local", 20, 29)


def test_corrupted_messages():
    def hook(k, t, m):
        if between(t, T0, 21):
            if k == "local":
                m["p"] = (float("nan"), 0.0, 0.0)
            elif k == "gps":
                m["lat"] = float("inf")
            elif k == "lidar":
                m["range"] = float("nan")
        return m
    f = Flight(40, hook)
    assert f.at(20.8)["sensor_health"]["odom_local"] == "FAULTY"
    assert all(math.isfinite(m["p"][0]) for m in f.sent("local", 0, 40))
    assert f.states(39) == ["TRACKING"]


def shock_hook(topics, tilt_deg):
    def hook(k, t, m):
        if k in topics:
            if between(t, T0, T0 + 0.05):
                m["a"] = (15.0, 10.0, 12.0)
            if t >= T0 and k == "imu_1" and tilt_deg:
                h = math.radians(tilt_deg) / 2   # small roll on top of the yaw
                x, y, z, w = m["q"]
                m["q"] = (w * math.sin(h), z * math.sin(h), z * math.cos(h), w * math.cos(h))
        return m
    return hook


def test_shock_with_tilt_change_is_an_extrinsic_shift():
    f = Flight(40, shock_hook(("imu_1",), 4.0))
    assert not f.at(19)["calibration_state"]["imu_1_extrinsic_shifted"]
    assert f.at(22)["calibration_state"]["overall_status"] == "SHIFTED"
    assert f.at(39)["calibration_state"]["overall_status"] == "SHIFTED"   # latched
    assert f.states(15) == ["TRACKING", "DEGRADED", "TRACKING"]


def test_shock_alone_or_on_both_imus_is_not_a_shift():
    for topics in (("imu_1",), ("imu_1", "imu_2")):
        f = Flight(35, shock_hook(topics, 0.0))
        assert f.at(34)["calibration_state"]["overall_status"] == "NOMINAL"


def test_same_input_gives_same_output():
    strip = lambda f: [{k: v for k, v in r.items() if k not in ("proc_latency_ms", "diag")} for r in f.records]
    assert strip(Flight(35, runaway)) == strip(Flight(35, runaway))


def test_hard_landing_felt_by_both_imus_is_not_a_shift():
    f = Flight(35, shock_hook(("imu_1", "imu_2"), 4.0))
    assert not f.at(34)["calibration_state"]["imu_1_extrinsic_shifted"]
