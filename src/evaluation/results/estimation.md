## 1. State estimation (simulation)

Survey drive of 66 s (≈5.8 m, two laps around
obs-1, a reverse and a 180° spin), 10 random seeds each. Wheel odometry is deliberately biased
(+5 % distance, +4 % turn rate, 0.02 rad/s gyro drift) and the LiDAR model uses the measured LD19
noise (σ = 0.35 cm) with 2 % dropped beams. Values are the mean over seeds
(worst seed in brackets).

| Metric | EKF-SLAM | EKF localization (known map) |
|---|---|---|
| Position RMSE | 2.7 (worst 3.3) cm | 1.5 (worst 1.6) cm |
| Position error, worst moment | 6.6 (worst 7.5) cm | 4.1 (worst 4.4) cm |
| Position error at end of run | 3.8 (worst 5.1) cm | 1.2 (worst 1.5) cm |
| Heading RMSE | 2.4 (worst 2.8) ° | 1.7 (worst 1.8) ° |
| Heading error, worst moment | 5.7 (worst 6.3) ° | 4.9 (worst 5.5) ° |
| Steps with error inside 3σ (consistency) | 100.0 (worst 100.0) % | 96.0 (worst 94.9) % |
| Steps with ≥1 landmark matched | 99.4 (worst 99.4) % | 100.0 (worst 100.0) % |
| Odometry-only position error at end | 63.9 (worst 66.9) cm | 63.9 (worst 66.9) cm |

**Mapping (EKF-SLAM).** Landmarks mapped per run: 2–2 (2 real cylinders),
false landmarks: 0 in 10 runs. Landmark position error: mean 1.9 cm,
worst 3.1 cm.

**Localization recovery** — localization started with the wrong pose while the robot stands at the
start mark (time until the error stays below 3 cm / 3°):

| Initial pose error | Converged after | Error after 10 s |
|---|---|---|
| 10 cm, +5° | 2.4 s | 1.0 cm / 0.6° |
| 15 cm, -8° | not within 10 s | 11.4 cm / 8.1° |
| 20 cm, +10° | 2.2 s | 0.5 cm / 0.2° |
| 28 cm, +15° | not within 10 s | 39.1 cm / 20.7° |
| 36 cm, +20° | not within 10 s | 34.4 cm / 17.8° |

![SLAM run](figures/slam_seed0.png)
![Localization run](figures/loc_seed0.png)
