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
