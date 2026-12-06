# Hardware results

All results measured on the real robot. Generated 2026-12-06 18:51 by
`src/evaluation/eval_hardware.py` from: LiDAR calibration (`lidar_noise/`), SLAM maps
(`hardware_maps/`), and navigation sessions recorded by `nav_metrics_logger` (`hardware_runs/`).
Simulation results are in `RESULTS.md`.

**Setup.** 29.7 × 29.7 cm differential-drive robot (wheel radius 3.67 cm, track 23.9 cm, 60 rpm
motors), ESP32 + micro-ROS for the wheels and odometry, LD19 LiDAR at the robot centre (0.21 m).
Arena 185 × 200 cm with two 20 cm cylinders at (0, 0) and (−0.425, 0.50) m. Robot starts at
(−0.535, −0.61) m facing +y.

## 1. Summary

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

## 2. Sensing and mapping

### 2.1 LiDAR noise (LD19, static wall, `ros2 run calibrations lidar_noise`)

| Range [m] | Samples | Range σ [cm] | Min–max spread [cm] | Bearing σ [°] (½ beam step) | Radius σ [cm] |
|---|---|---|---|---|---|
| 0.523 | 3000 | 0.22 | 0.9 | 0.36 | 0.43 |
| 1.025 | 3000 | 0.35 | 1.4 | 0.36 | 0.71 |
| 1.525 | 3000 | 0.29 | 1.2 | 0.36 | 0.58 |

The EKF uses σ_range = 2 cm, σ_bearing = 0.01 rad, σ_radius = 2 cm — deliberately wider than the raw
sensor noise, to also cover circle-fit error on a 10 cm cylinder seen by only a few beams.

### 2.2 EKF-SLAM maps built on the robot (2 mapping sessions)

| Map (session) | Landmarks | obs-1 error [cm] | obs-2 error [cm] | Cylinder-to-cylinder distance error [cm] | Start-heading offset that explains the map [°] | Residual after that rotation [cm] | Fitted radius [cm] (true 10) | Map σ x/y [cm] |
|---|---|---|---|---|---|---|---|---|
| `saved_map_62.yaml` (06 Dec 16:35) | 2 | 10.6 | 17.4 | 1.6 | +8.7 | 2.8 / 1.4 | 10.5 / 10.6 | 2.3/2.1 · 2.7/2.0 |
| `saved_map_1.yaml` (06 Dec 18:18) | 2 | 16.0 | 23.9 | 1.8 | +12.2 | 2.4 / 0.4 | 10.4 / 10.9 | 2.1/2.1 · 2.4/2.0 |

**Map shape is accurate; map placement is not.** In every session the distance between the two
mapped cylinders is within 1.8 cm of the true 65.6 cm, and the fitted radii are
within 0.9 cm of 10 cm. The large absolute errors come from the map frame as a whole being
turned: rotating the measured layout about the start pose by +8.7° and +12.2°
reproduces the maps to within 2.8 cm. The map is anchored to `initial_theta`, so a
heading error at the start turns the whole map. Both sessions are off **in the same direction by a
similar amount** (mean +10.5°), which points to a systematic cause: most likely the
LD19's 0° is turned about 10° from the robot's forward axis (fix: yaw of the
`base_link -> lidar_link` transform), or the robot is consistently placed rotated on the start mark.

*Effect on navigation:* localization and the cylinders share this rotated frame, so the robot
avoids the cylinders correctly. The arena walls are fixed at their measured coordinates, so
relative to the robot they can be off by up to ~22 cm near the far corners.

![Hardware maps](figures/hardware_map.png)

## 3. Localization and navigation on the robot

Recorded sessions: 1 with goals (sessions without a goal are skipped).

In the trajectory plots the grey discs are the measured cylinder positions and the red dashed
circles are the cylinders as mapped. The robot localizes and plans in the mapped frame (see section 2.2).

**Per goal.** End and heading errors are relative to the localization estimate (where the robot
believes it stopped), not tape-measured.

| Session | Goal | Result | Goal pose (x, y, yaw) | Time [s] | Path [m] | Driven [m] | End error [cm] | Heading error [°] | Cross-track RMS / max [cm] | Spot-turn direction changes | MPC solve median / max [ms] | Time tracking / turning / approach / final turn [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 20261206_182615 | 1 | reached | (+0.09, +0.48, +1°) | 15.86 | 1.331 | 1.326 | 2.67 | 0.02 | 0.73 / 1.38 | 0 | 12.51 / 19.23 | 12.9 / 0.0 / 1.4 / 1.6 |
| 20261206_182615 | 2 | reached | (+0.45, -0.52, -179°) | 15.56 | 1.112 | 1.131 | 0.5 | -0.83 | 1.27 / 2.75 | 0 | 12.21 / 21.2 | 11.7 / 0.0 / 1.3 / 2.6 |
| 20261206_182615 | 3 | reached | (-0.50, -0.51, +91°) | 13.99 | 0.953 | 1.02 | 3.43 | -0.64 | 0.94 / 1.53 | 0 | 12.41 / 17.67 | 10.1 / 0.0 / 1.5 / 2.4 |

**Localization during the runs** (EKF localization against the saved map; σ is the filter's own
1-sigma uncertainty):

| Session | Duration [s] | Pose rate [Hz] | Longest gap [s] | Position σ median / max [cm] | Heading σ median / max [°] |
|---|---|---|---|---|---|
| 20261206_182615 | 78 | 5.0 | 0.20 | 0.8 / 2.8 | 0.6 / 2.3 |

**Summary.** Cells show median / worst over reached goals. "EKF estimate" errors are where the robot *believes*
it stopped; tape-measured errors (if filled in) are the ground truth.

| Metric | Value |
|---|---|
| Goals reached | 3 / 3 (1 session(s)) |
| Time to goal [s] | 15.6 / 15.9 |
| Final position error, EKF estimate [cm] | 2.7 / 3.4 |
| Final heading error, EKF estimate [°] | 0.6 / 0.8 |
| Final position error, tape-measured [cm] | not measured |
| Cross-track error RMS [cm] | 0.9 / 1.3 |
| Cross-track error max [cm] | 1.5 / 2.8 |
| Planned path [m] | 1.1 / 1.3 |
| Driven (wheel odometry) [m] | 1.1 / 1.3 |
| MPC solve time median / 95th pct [ms] (robot PC) | 12.4 / 12.5 · 16.4 / 16.8 |
| MPC solve time, worst [ms] | 19.2 / 21.2 |
| Direction changes in on-the-spot turns | 0.0 / 0.0 |
| Learnt coast-after-stop time [s] | 0.2 / 0.3 |
| EKF pose σ at goal, x / y [cm] | 1.1 / 2.1 · 0.9 / 1.8 |



![run_20261206_182615](figures/hardware_run_20261206_182615.png)

## 4. Robot vs simulation

Simulation column: nominal drivetrain model (150 ms delay, 300 ms motor lag, 2 cm/s stiction) from
`RESULTS.md`. The robot behaves as the simulation predicted, so the model is a fair stand-in for
tuning.

| Metric | Robot | Simulation |
|---|---|---|
| Goals reached | 3/3 | 50/50 |
| Final position error, median / worst [cm] | 2.7 / 3.4 (EKF estimate) | 1.5 / 3.5 (true pose) |
| Final heading error, median / worst [°] | 0.6 / 0.8 | 2.0 / 4.0 |
| Cross-track error RMS, median [cm] | 0.9 | 0.9 |
| Cross-track error, worst [cm] | 2.8 | 3.3 |
| Time to goal, median [s] | 15.6 | 18.0 |
| Driven / planned length | 1.02 | 0.99 |
| MPC solve time, median / worst [ms] | 12.4 / 21.2 (robot PC) | 4.7 / 8.4 (dev PC) |
| Direction changes in on-the-spot turns, worst | 0.0 | 2.0 |

## 5. Known issues and next steps

1. **Start-heading offset of +10° in every map** (section 2.2). Check the LD19's
   mounting angle and set the yaw of the `base_link -> lidar_link` transform, or place the robot
   more carefully; then remap. Until then, wall clearance near the far corners is not reliable.
2. **Errors are self-reported.** Goal errors come from the robot's own localization. Fill
   `measured_final_x/y/yaw_deg` in `hardware_runs/<session>/goals.csv` with tape measurements and
   rerun this script to get the true accuracy.
3. **Small sample.** 3 goals so far. Record more runs (every `nav_hardware.launch.py` session
   is logged automatically) to tighten these numbers.
4. **Localization recovery is limited** (simulation, `RESULTS.md` §1): it recovers from about 10–20 cm
   start error, not reliably beyond. Use RViz "2D Pose Estimate" if the robot starts off the mark.
