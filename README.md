# UAV Odometry & Health Supervisor

A ROS1 node that watches the sensors and the two odometry streams of a UAV, decides what can be
trusted, and publishes a tracking state, a covariance and gated copies of the odometry and GPS.
It does not estimate odometry and does not command the vehicle.

![Result on supervisor.bag](docs/timeline.png)

## The problem

The UAV navigates on visual-inertial odometry (VIO) and GPS. When either one fails or drifts, the vehicle no longer knows
where it is, and the bad data looks like any other message to the nodes that use it. In the recorded flight sensors
drop out, a compass drifts, GPS fixes land 59 m away, odometry runs away and a shock moves a sensor mount, some of it at the same time.

The supervisor has to answer four questions, continuously and using only data that has already arrived:

1. **Which sensor is wrong?** Test each stream alone, then against the others.
2. **Can the odometry still be trusted?** Compare local with ENU, with the IMU as referee.
3. **What should other nodes be told?** One tracking state, a health level per stream, and a covariance.
4. **When is it safe again?** Only after a period of clean data, so the state does not flicker.

## See it run

![Replay at 507 s: odometry blocked, state LOST](docs/replay.png)

The picture is 507 s into the flight. Local odometry has run away, so it is blocked and the state is LOST.
For the animated version, download [docs/replay.html](docs/replay.html) and open it in a browser. It replays the log of a
real run, with a button for each fault.

## Run it

Works on Ubuntu 22.04 and 20.04. `setup.sh` picks the build by itself:

| Machine | What `setup.sh` does | Needs |
|---|---|---|
| Ubuntu 22.04, or any Linux without ROS Noetic | builds a Docker image with ROS Noetic inside | sudo and internet; installs Docker if missing |
| Ubuntu 20.04 with ROS Noetic | installs missing packages, runs `catkin_make` | ROS Noetic in `/opt/ros/noetic` |

The commands are the same on both:

```bash
git clone https://github.com/T-Rajeev30/uav-odometry-supervisor.git submission && cd submission
./setup.sh                                          # once, a few minutes with Docker
./run.sh /path/to/supervisor.bag                    # plays the bag, log in /tmp/supervisor_log.jsonl
./run.sh /path/to/supervisor.bag /path/to/log.jsonl
RATE=5 ./run.sh /path/to/supervisor.bag             # faster than real time
./run.sh                                            # node only, play the bag yourself
```

`run.sh` stops by itself when the bag ends. Without a bag, stop it with Ctrl-C.

If you play the bag yourself, both `rosbag play --clock` and plain `rosbag play` work. With
`/use_sim_time` set the node follows `/clock`; otherwise it takes time from the message stamps
(`time_source` parameter). Restart the node before replaying a bag. In Docker the node uses the host network and
`ROS_MASTER_URI`, so ROS1 tools on the same machine or in another host-network container see its topics.

To record the outputs on a machine without ROS1, run this in a second terminal:

```bash
docker run --rm -it --network host -v "$PWD":/out --entrypoint bash uav-supervisor -c \
  "source devel/setup.bash && rosbag record -O /out/outputs.bag -e '/supervisor/.*'"
```

Clean and rebuild after changing the code or the parameters:

```bash
rm -rf build devel src/CMakeLists.txt               # native build
docker rmi uav-supervisor                           # Docker build
./setup.sh
```

### Check that it works

```bash
python3 -m pip install -r validation/requirements.txt
python3 -m pytest src/uav_supervisor/test                                             # 32 tests, no ROS needed
python3 validation/evaluate.py /path/to/supervisor.bag /tmp/supervisor_log.jsonl      # log format and metrics
```

`evaluate.py` checks every log line against the submission format, then prints the detection delay of each fault, the state
changes and the errors against ground truth. The expected numbers are in [Results](#results).

### Troubleshooting

| Problem | Fix |
|---|---|
| `permission denied` from Docker | the scripts fall back to `sudo docker`; enter your password when asked |
| `Cannot connect to the Docker daemon` | `sudo systemctl start docker` |
| Changed a parameter, nothing happened | the Docker image holds a copy: run `./setup.sh` again |
| State stays INITIALIZING | no input arrives: check that the bag is playing on the same `ROS_MASTER_URI` |
| Log or timestamps look wrong on a second playback | restart the node before each playback |

## Topics

Inputs: `/sensor/imu_1`, `/sensor/imu_2`, `/sensor/baro`, `/sensor/lidar`, `/odometry/local`,
`/odometry/enu`, `/degraded/fix`. Ground truth is not subscribed. It is used offline only: by `validation/evaluate.py`,
and as the grey comparison path in the replay.

| Output | Type | Content |
|---|---|---|
| `/supervisor/tracking_status` | String | INITIALIZING, TRACKING, DEGRADED, LOST |
| `/supervisor/sensor_health` | String (JSON) | HEALTHY / DEGRADED / FAULTY / DEAD for 7 streams |
| `/supervisor/calibration_state` | String (JSON) | extrinsic shift, gyro bias, overall |
| `/supervisor/covariance` | String (JSON) | position, velocity and yaw variance |
| `/supervisor/gated_odometry` | Odometry | `/odometry/local` while trusted, with our covariance |
| `/supervisor/gated_gps` | NavSatFix | accepted fixes, with our covariance |
| `/supervisor/diagnostics` | String (JSON) | extra: confidences, residuals, reason for each fault |

The JSON topics and `supervisor_log.jsonl` follow the submission spec exactly. The spec has no field for
per-sensor confidence, so that goes to `diagnostics`.

## Architecture

![How the supervisor works](docs/overview.png)

- **Data path (blue).** Raw odometry and GPS pass through a gate each. A message passes only while its source is trusted.
- **Trust path (orange).** The sensor checks feed one health latch per stream. The latches drive the state machine, the covariance and the gates.
- **Reference signals (dashed).** One sensor is used to check another, e.g. IMU `dv` against odometry velocity.

The same flow with every module and connection:

![Detailed architecture](docs/architecture.png)

`core.py` and everything below it is plain Python. `scripts/supervisor_node.py` only does ROS: subscriptions,
clock, publishing. The tests and the offline replay therefore exercise the same code that runs live.

| File | Job |
|---|---|
| `health.py` | health latch with hysteresis, timing checks |
| `sensor_monitors.py` | IMU, barometer, LiDAR, GPS |
| `odometry_monitor.py` | each odometry alone, then local vs ENU |
| `heading_monitor.py` | three-way yaw vote |
| `calibration_monitor.py` | mounting shift, gyro bias |
| `covariance.py` | system covariance |
| `state_machine.py` | tracking state |
| `config/supervisor.yaml` | every threshold |

## How decisions are made

### Validity and hysteresis

Each message gets a verdict: OK, WARN or BAD. A latch turns verdicts into a level and a `trusted` flag:

- WARN lowers the level to DEGRADED but the data stays usable.
- BAD messages are never forwarded. `fault_n` in a row make the stream FAULTY and untrusted.
- No message for `dead_s` makes it DEAD.
- Trust returns only after `recover_s` seconds of clean data containing at least `recover_n` samples.
  Any bad sample restarts the count.

Timing: latency = arrival - header stamp, and the rate is counted over 2 s. Either one being out of range
for 1 s gives WARN. This is how CPU throttling and dropped frames show up.

### Confidence

Each residual `r` with limit `L` becomes `c = clip(2 (1 - r/L), 0, 1)`: full confidence up to half the
limit, zero at the limit. A stream takes its worst check. Confidence falls immediately and recovers
gradually; an untrusted stream counts as 0.

### Sensors

- **IMU.** A sample is bad if it is non-finite, frozen, `||a| - g| > 8 m/s²` or `|w| > 6 rad/s`. The IMU is FAULTY
  when over 30 % of the last 0.5 s is bad, so a shock lasting a few samples does not condemn it.
- **Barometer.** The altitude must match `44330 (1 - (p/1013.25)^0.1903)` within 15 m, must not jump faster than
  15 m/s, and its climb over 2 s must agree with odometry (5 m WARN, 10 m BAD). Gusts give WARN, garbage gives FAULTY.
- **LiDAR.** The sensor returns -1 when there is no echo. The flight is at 100 m, where that is normal. It is BAD only
  below 50 m. Range change over 1 s is compared with odometry climb; a mismatch over 4 m is WARN, because rough terrain
  is not a broken sensor. LiDAR vs barometer consistency follows from both being compared with the same climb.
- **GPS.** Innovation = (fix - last good fix) - (odometry displacement over the same interval). Using displacements
  keeps slow VIO drift, about 90 m by the end, out of the test. Limit: `4 + 3 dt` m horizontally, `6 + dt` m vertically.
  One bad fix is dropped; two in a row make GPS FAULTY. It then needs three good fixes.

### IMU yaw vs odometry yaw

Three yaw sources: imu_1, imu_2 and odometry. For each pair the difference minus a slowly learned baseline
(20 s time constant) is the residual. A pair fails if the residual exceeds 10° or the difference moves more than
4.5° in 2 s. The source present in both failing pairs is the culprit. With only two sources left the fault cannot be
isolated, so both become DEGRADED. The rate test catches ramps and steps early; the absolute test catches slow drift.

### Local vs ENU odometry

The frames differ by an unknown origin and yaw, so positions are not subtracted. The yaw offset `psi` is learned while
both are trusted, and the residual is `|R(psi) v_local - v_enu|` at the same stamp, limit 1.5 m/s.
To decide which one is wrong:

1. If one is already distrusted, it stays the suspect.
2. Otherwise compare each with the IMU: `|dv_odom - integral(R a) dt|` over 1 s. The clearly larger one is wrong.
3. If that does not separate them, both are distrusted.

Each stream is also checked alone: a position step must match its own reported velocity within 1.5 m, and velocity
must not jump by more than 3 m/s. When a stream returns after an outage, its displacement since the last good moment must match
the other stream within `5 m + 5 %`. If not, its frame was reset and it gets 10 s more probation.

### Calibration and extrinsic shift

imu_1 is considered shifted when it feels a shock (over 5 m/s²) that imu_2 does not, and its tilt relative to imu_2
stays changed by more than 2° afterwards. Tilt is referenced to gravity, so magnetic interference cannot cause it. The flag latches,
since a moved mount does not move back in flight. The heading baseline is updated for the new mounting angle, so imu_1 is usable again.
Gyro bias is the low-pass filtered rate difference between the IMUs, unhealthy above 0.03 rad/s.

### Covariance

Incoming covariance is ignored (`/odometry/local` publishes all zeros).

```
F(c...)  = product of (2 - c)^2                       1 if trusted, x4 for each lost source
pos_xy   = (base + (0.05 d)^2 + coast^2) F(local, enu, gps)
pos_z    = F(baro, local) / sum(1/sigma_i^2)          odometry, baro, GPS, LiDAR that are trusted
vel      = (0.2^2 + r_local_enu^2) / n_odom  F(local, enu)     grows with time if n_odom = 0
yaw      = ((2 deg)^2 + worst trusted yaw residual^2) F(imu_1, imu_2)
```

`base` is 2.5² m² after an accepted fix, `d` is the distance flown since, and `coast` is motion while no odometry is trusted.
This describes how well the *system* knows its position. `gated_odometry` is never corrected by GPS, so its message
covariance also includes drift over the whole distance flown.

### State machine

![States](docs/state_machine.png)

| From | To | Condition |
|---|---|---|
| INITIALIZING | TRACKING | both IMUs, baro, LiDAR and both odometries HEALTHY for 2 s |
| TRACKING | DEGRADED | any stream untrusted, or a shock under review |
| DEGRADED | LOST | local odometry untrusted for 2 s |
| LOST | DEGRADED | local odometry trusted for 1 s, after its own 3 s probation |
| DEGRADED | TRACKING | every stream trusted for 3 s |

LOST depends on `/odometry/local` alone, even if ENU is fine, because `gated_odometry` is the only odometry the
downstream nodes get. Two seconds blind is 15 m at cruise speed. GPS counts only after it has been acquired once: the
mission is VIO-first, so having no fix on the ground is shown in `sensor_health` but does not block TRACKING.

### Scenarios

| Scenario | Detected by | Level, gate | State | Recovery |
|---|---|---|---|---|
| CPU throttling, latency, dropped frames | latency, rate, silence | odometry DEGRADED; DEAD and gated if silent 0.5 s | DEGRADED if silent, LOST after 2 s | 3 s and 20 messages clean |
| Dark scene, poor VIO | step vs twist, IMU dv, local vs ENU | odometry FAULTY, gated | DEGRADED, LOST after 2 s | same, plus re-entry position |
| Compass conflict | yaw vote | that IMU FAULTY | DEGRADED | 2 s in agreement |
| LiDAR over terrain | range vs climb | LiDAR DEGRADED | unchanged | 2 s clean |
| Baro in wind | climb vs odometry | baro DEGRADED, FAULTY if gross | DEGRADED if FAULTY | 3 s, 10 samples |
| GPS jump | innovation | fix dropped; second one FAULTY | DEGRADED at the second | 3 good fixes |
| GPS loss | 4.5 s silence | GPS DEAD, gated | DEGRADED | 3 good fixes |
| Sensor dropout | silence | DEAD | DEGRADED | `recover_s`, `recover_n` |
| Corrupted data | non-finite, quaternion norm, ISA, stamps | message dropped, then FAULTY | DEGRADED | as above |
| Shock, mount shift | one-sided shock + lasting tilt | calibration SHIFTED | DEGRADED during review | 3 s; flag stays |

## Parameters

All in `config/supervisor.yaml` with units and the measured healthy maximum next to each limit.
[docs/thresholds.md](docs/thresholds.md) shows how they were derived.

## Results

Measured on `supervisor.bag`, played through the node in the Docker image (ROS Noetic, `RATE=5`). A real-time run
gave the same 27 state changes, with timings within about 0.1 s:

| Stream | Fault | Detected after | HEALTHY again after it ended |
|---|---|---|---|
| lidar | dropout, 54 s | 0.48 s | 2.0 s |
| imu_1 | compass ramp, 140 s | 1.2 s | 4.0 s |
| odom_local | dropout, 231 s | 0.52 s | 3.0 s |
| imu_1 | noise then dropout, 278 s | 0.12 s | 3.0 s |
| gps | loss, 358 s | 4.5 s | 2.8 s |
| odom_enu | dropout, 409 s | 0.42 s | 3.0 s |
| gps | two fixes 59 m off, 459 s | first fix, dropped | 4.2 s |
| imu_1 | shock and 50° yaw step, 503 s | 0.1 s | 4.2 s |
| odom_local | runaway then frozen, 503 s | 0.1 s | 4.0 s |
| baro | garbage then dropout, 547 s | first sample | 3.1 s |

- 27 state changes in 752 s, none shorter than 2 s.
- Local and ENU speed differ by at most 0.56 m/s while odometry is passed on, and by up to 44.5 m/s while it is blocked.
- Worst forwarded GPS fix was 7.6 m from ground truth, worst rejected one 59.1 m.
- Position error stays within 3 sigma for the whole flight and within 1 sigma 68 % of the time. The drift
  constant came from this same flight, so this shows consistency, not independent proof.
- Outside the staged faults, imu_2 is flagged for 4 s at take-off (its compass snaps by 8°) and LiDAR for 2 s near its
  maximum range. GPS is DEAD until its first usable fixes at 63 s.
- 32 unit and scenario tests pass.

To reproduce, on any machine with Python 3 (`pip install -r validation/requirements.txt`):

```bash
python3 validation/replay_offline.py supervisor.bag out.jsonl     # same core, no ROS
python3 validation/evaluate.py supervisor.bag out.jsonl           # uses ground truth
python3 validation/plot_timeline.py out.jsonl docs/timeline.png
python3 validation/check_topics.py recorded_outputs.bag supervisor_log.jsonl
```

## Limits

See [docs/design.md](docs/design.md).
