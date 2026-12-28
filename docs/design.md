# Design notes and challenges

## Choices

**Latch per stream, one small state machine.** Each stream owns its own hysteresis, so a fault stays where it
happened. The tracking state only sees "trusted or not". Sensor recovery and localisation recovery are therefore separate:
imu_1 can be healthy again while the system is still DEGRADED.

**Python.** About 600 messages per second at well under a millisecond each. C++ would add volume, not capability.

**Fixed 50 Hz evaluation grid.** State depends on bag time, not on how often callbacks run, so replays are repeatable.

**ENU is not substituted for local odometry when local fails.** It would keep `gated_odometry` alive, but the
consumer would silently receive a different estimator. Reporting LOST is more honest. It is the first extension to discuss.

## Challenges

**The IMU cannot check its own compass here.** The first idea for the ramp at 140 s was to compare compass yaw with
integrated gyro. In the data the gyro of imu_1 contains the same 3.5°/s, so the self-check residual stays under 0.2°. Only the
vote against imu_2 and odometry finds it. It also shows as a gyro bias, so `imu_bias_healthy` goes false too.

**Frames that cannot be subtracted.** Local and ENU differ by about 48° and by origin. An early version fed the raw local yaw
to the heading vote before ENU had started; when the offset became known, it looked like a 46° heading jump and ENU was
blamed for the rest of the flight. Odometry yaw is now withheld until it can be expressed in ENU.

**A frozen odometry looks healthy.** From 508 s local odometry reports zero position and zero velocity. It is consistent with
itself, and at constant speed the IMU sees no acceleration either. What rejects it is the comparison with ENU plus the rule that
an already distrusted stream stays the suspect.

**-1 from the LiDAR.** It is most of the flight and it is not a fault: the ground is out of range. The verdict needs the
expected height.

**VIO drifts by about 90 m.** Comparing GPS with odometry position would reject good GPS late in the flight. Comparing displacements
between fixes does not.

**What the covariance means.** The local estimate really is tens of metres off by the end, but the system also has GPS. The
covariance topic describes the system; the covariance inside `gated_odometry` includes the full drift.

**Shock or broken sensor.** Both start with a large acceleration. A shock is a few samples, so the IMU check uses a fraction over
0.5 s, and the shift decision waits 1.5 s and is dropped if imu_1 has become untrusted.

## Limits

- Tuned and evaluated on the same single flight. The synthetic tests vary the faults but are simpler than real data.
- GPS loss takes 4.5 s to report, because healthy gaps reach 3.3 s.
- The compass ramp is reported 1.2 s after it starts; a drift slower than about 0.5°/s would be absorbed by the baseline.
- Up to three odometry messages (0.3 s) pass before a stream is called FAULTY. They are individually rejected, not forwarded.
- A shock that moves the mount and is felt by both IMUs is not reported as a shift, to avoid false alarms on landing.
- There is no camera topic in the bag. A camera mount shift is inferred from imu_1, assuming it is mounted with the camera,
  and poor visual features are seen only through their effect on odometry.
- Slow VIO drift shared by both odometries is not flagged as a fault; it only raises the covariance.
