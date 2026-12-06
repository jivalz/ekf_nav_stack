"""Run every evaluation and assemble results/RESULTS.md (tables + figures for the documentation).

    python3 make_report.py                  # everything (~3-5 min, 4 parallel simulations)
    python3 make_report.py --jobs 2         # gentler on a laptop
    python3 make_report.py --hardware-only  # only re-read lidar noise, saved map and robot runs
"""
import argparse
import os
import subprocess
import sys
import time

import sim_world as W

HERE = os.path.dirname(os.path.abspath(__file__))


def run(script, *args):
    print(f'== {script} {" ".join(args)}', flush=True)
    subprocess.run([sys.executable, os.path.join(HERE, script), *args], cwd=HERE, check=True,
                   stdout=subprocess.DEVNULL)


def main():
    os.nice(10)   # stay responsive: the laptop keeps priority over the evaluation
    for v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
        os.environ[v] = '1'
    ap = argparse.ArgumentParser()
    ap.add_argument('--hardware-only', action='store_true')
    ap.add_argument('--seeds', type=int, default=10, help='estimation seeds')
    ap.add_argument('--nav-seeds', type=int, default=5)
    ap.add_argument('--random-goals', type=int, default=5)
    ap.add_argument('--jobs', type=int, default=4, help='parallel navigation simulations')
    a = ap.parse_args()
    if not a.hardware_only:
        run('eval_estimation.py', '--seeds', str(a.seeds))
        run('eval_navigation.py', '--seeds', str(a.nav_seeds), '--random-goals', str(a.random_goals),
            '--jobs', str(a.jobs))
    run('eval_hardware.py')

    parts = []
    for name in ('estimation.md', 'navigation.md', 'hardware.md'):
        p = os.path.join(W.RESULTS, name)
        parts.append(open(p).read() if os.path.exists(p) else f'*({name} not generated yet)*\n')
    header = f"""# EKF navigation stack: results

Generated {time.strftime('%Y-%m-%d %H:%M')} by `src/evaluation/make_report.py`. Every simulated number is reproducible
from the seeds; per-run data are in `estimation_runs.csv` and `navigation_goals.csv`.

**Test setup.** Arena 185 × 200 cm, two cylinders (r = 10 cm) at (0, 0) and (−0.425, 0.50) m, map
origin at the centre cylinder. Robot: 29.7 × 29.7 cm differential drive, wheel radius 3.67 cm,
track 23.9 cm, 60 rpm motors (≈ 0.23 m/s per wheel), ESP32 + micro-ROS, LD19 LiDAR at the robot
centre (0.21 m high). Software: EKF-SLAM / EKF localization on range–bearing–radius cylinder
landmarks, A* on a 2 cm grid with footprint-aware inflation, CasADi/IPOPT tracking MPC (N = 15,
dt = 0.1 s, per-wheel speed limits).

Contents: [1. State estimation](#1-state-estimation-simulation) ·
[2. Navigation](#2-navigation-a--mpc-closed-loop-simulation) · [3. Hardware](#3-hardware-results)

"""
    with open(os.path.join(W.RESULTS, 'RESULTS.md'), 'w') as f:
        f.write(header + '\n'.join(parts))
    print('wrote', os.path.join(W.RESULTS, 'RESULTS.md'))


if __name__ == '__main__':
    main()
