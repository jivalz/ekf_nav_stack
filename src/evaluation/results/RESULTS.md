# EKF navigation stack: results

Generated 2026-12-06 18:51 by `src/evaluation/make_report.py`. Every simulated number is reproducible
from the seeds; per-run data are in `estimation_runs.csv` and `navigation_goals.csv`.

**Test setup.** Arena 185 × 200 cm, two cylinders (r = 10 cm) at (0, 0) and (−0.425, 0.50) m, map
origin at the centre cylinder. Robot: 29.7 × 29.7 cm differential drive, wheel radius 3.67 cm,
track 23.9 cm, 60 rpm motors (≈ 0.23 m/s per wheel), ESP32 + micro-ROS, LD19 LiDAR at the robot
centre (0.21 m high). Software: EKF-SLAM / EKF localization on range–bearing–radius cylinder
landmarks, A* on a 2 cm grid with footprint-aware inflation, CasADi/IPOPT tracking MPC (N = 15,
dt = 0.1 s, per-wheel speed limits).

Contents: [1. State estimation](#1-state-estimation-simulation) ·
[2. Navigation](#2-navigation-a--mpc-closed-loop-simulation) · [3. Hardware](#3-hardware-results)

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

## 2. Navigation: A* + MPC (closed-loop simulation)

150 goals: 5 seeds × 10 goals × 3 drivetrain
models. Fixed goals include passes through the 45.6 cm gap between the cylinders and final
headings ~180° from the arrival direction; the rest are random reachable poses. Errors are
measured on the **true** simulated pose; the controller only sees the noisy, biased localization
estimate. Cells show median / worst.

| Drivetrain model | Goals reached | Final position error [cm] | Final heading error [°] | Cross-track error RMS / max [cm] | Closest approach to obstacle [cm] | Passes through gap | Time to goal [s] | Max direction changes in on-the-spot turns, per goal |
|---|---|---|---|---|---|---|---|---|
| **responsive** (100 ms delay, τ = 120 ms, stiction 0 cm/s) | 50/50 | 2.5 / 5.2 | 1.1 / 3.7 | 1.0 / 3.4 | 4.2 | 21 | 16.9 / 20.5 | 1 |
| **nominal** (150 ms delay, τ = 300 ms, stiction 2 cm/s) | 50/50 | 1.5 / 3.5 | 2.0 / 4.0 | 0.9 / 3.3 | 3.6 | 21 | 18.0 / 22.9 | 2 |
| **sluggish** (200 ms delay, τ = 450 ms, stiction 3 cm/s) | 50/50 | 1.5 / 2.9 | 2.5 / 5.1 | 1.0 / 3.4 | 2.3 | 20 | 20.2 / 25.0 | 3 |

| Planner / controller | Value |
|---|---|
| A* planning time (2 cm grid, 92×100 cells) | median 10 ms, worst 27 ms |
| Path length / straight-line distance | median 1.02× (detours around obstacles) |
| Distance driven / planned path length | median 0.98 |
| MPC solve time (IPOPT, N = 15, this PC) | median 4.7 ms, 95th pct 6.5 ms, worst 8.7 ms (budget 100 ms) |
| Collisions | 0 |
| Failed goals | 0 |

![Trajectories](figures/nav_trajectories.png)
![Accuracy, safety and timing](figures/nav_accuracy_safety_timing.png)

## 3. Hardware results

See [hardware_results.md](hardware_results.md) for the full hardware report.

| Metric | Result |
|---|---|
| LiDAR range noise (LD19, 0.5–1.5 m) | 0.22–0.35 cm σ |
| SLAM: mapping sessions | 2, both cylinders found each time, 0 false landmarks |
| SLAM: map shape (cylinder-to-cylinder distance error) | 1.6 / 1.8 cm |
| SLAM: map placement (whole-map rotation from start heading) | +8.7° / +12.2° |
| Navigation goals reached | 3 / 3 |
| Final position error (EKF estimate) | 0.5–3.4 cm |
| Final heading error | ≤ 0.8° |
| Path-following error (cross-track RMS) | 0.7–1.3 cm |
| MPC solve time on the robot PC | 12 ms median, 21 ms worst (100 ms budget) |
| Shaking at the goal (direction changes in on-the-spot turns) | 0 |
