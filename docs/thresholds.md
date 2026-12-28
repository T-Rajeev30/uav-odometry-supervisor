# Where the thresholds come from

Residuals were measured on `supervisor.bag` with the fault windows cut out, and each limit was placed between the
healthy maximum and the fault. One flight is a small sample, so these need re-checking on other flights.

| Residual | Healthy 99 % | Healthy max | During fault | Limit |
|---|---|---|---|---|
| yaw difference imu_1 - imu_2 over 2 s | 2.3° | 2.9° | 6.7° or more (ramp) | 4.5° |
| yaw difference imu_1 - odometry over 2 s | 0.7° | 2.3° | 6.8° or more | 4.5° |
| yaw difference imu_2 - odometry over 2 s | 2.3° | 3.5° | about 8° (take-off) | 4.5° |
| local vs ENU horizontal velocity | 0.39 m/s | 0.67 m/s | 8 to 45 m/s | 1.5 m/s |
| odometry dv vs imu_2 dv over 1 s | 0.72 m/s | 0.99 m/s | 7.1 m/s or more | 3 m/s |
| odometry dv vs imu_1 dv over 1 s | 1.55 m/s | 1.97 m/s | 6.8 m/s or more | 3 m/s |
| local position step vs twist | 0.34 m | 1.0 m | 340 m | 1.5 m |
| baro vs ENU climb over 2 s | 1.9 m | 3.8 m | hundreds of m | 5 / 10 m |
| baro rate | 4.2 m/s | 6.9 m/s | hundreds of m/s | 15 m/s |
| ISA altitude vs reported | - | 2 m | hundreds of m | 15 m |
| LiDAR vs ENU climb over 1 s | 2.7 m | 3.1 m | - | 4 m |
| GPS innovation, horizontal | 6.6 m | 7.3 m at dt = 2 s | 59 m | 4 + 3 dt m |
| GPS innovation, vertical | 1.7 m | 4.1 m | 12.5 m | 6 + dt m |
| imu acceleration deviation from g | - | 6.6 (landing, imu_1) | up to 235 m/s² | 8 m/s² |
| relative tilt change after a shock | - | - | 3.8°, 5.5° | 2° |

Timeouts sit above the longest healthy gap: 21 ms for imu_1, 33 ms for imu_2, 0.24 s for baro, 0.22 s for local odometry
and 3.3 s for GPS. Local odometry has a constant latency of about 0.1 s (0.22 s worst), hence the 0.35 s limit.

`sigma_gps_m = 2.5` is an ordinary figure for a consumer receiver. `drift_frac = 0.05` was chosen from the drift
seen in this flight, so the covariance check in the README is a consistency check, not an independent validation.

## Events in the bag

| t (s) | Event |
|---|---|
| 52 | imu_2 compass snaps by about 8° at take-off (looks real rather than injected) |
| 54 - 64 | LiDAR silent |
| 140.3 - 155.2 | imu_1 yaw ramps at 3.5°/s |
| 230.8 - 240.9 | local odometry silent |
| 277.8 - 287.8 | imu_1 noise, then silent |
| 320.0 | shock on imu_1, then a permanent rotation of about 4° |
| 358 - 366.4 | GPS silent |
| 408.7 - 418.7 | ENU odometry silent |
| 458.7, 460.1 | two fixes 59 m off |
| 503.2 - 515.2 | second shock with a 50° yaw step |
| 503.3 - 513.4 | local odometry runs away, then sits at the origin |
| 546.9 - 556.9 | barometer garbage, then silent |
| 718 | last GPS fix; landing at 738 |
