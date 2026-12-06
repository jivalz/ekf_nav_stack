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
