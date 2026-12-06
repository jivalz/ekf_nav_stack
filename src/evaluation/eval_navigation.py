"""Closed-loop A* + MPC navigation in simulation (astar_hardware + mpc_hardware).

A simulated differential-drive robot (per-wheel speed limit, command delay, first-order motor
lag, wheel stiction, biased odometry) is driven by the real planner and controller. Localization
is modelled as the true pose plus a slowly drifting bias (up to ±2 cm, ±1.5°) and 0.8 cm noise.
Each run visits 5 fixed goals (including passes between the cylinders and ~180° final turns)
plus random goals. Writes results/navigation.md, results/navigation_goals.csv and figures.

    python3 eval_navigation.py [--seeds 5] [--random-goals 5] [--jobs 4]
"""
import argparse
import csv
import json
import math as m
import os
import subprocess
import sys
import time

import numpy as np

import sim_world as W

FIXED_GOALS = [(0.05, 0.62, -m.pi / 2), (-0.58, -0.40, m.pi / 2), (0.30, 0.60, m.pi),
               (0.45, -0.60, m.pi), W.START]
SIM_DT = 0.02


def worker(drivetrain, seed, n_random, traj_out):
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Path
    from rclpy.time import Time

    from global_planner.astar_hardware import AStarHardware
    from global_planner.mpc_hardware import MPCHardware

    dt_cfg = W.DRIVETRAINS[drivetrain]
    rng = np.random.default_rng(1000 + seed)
    rclpy.init()
    planner, mpc = AStarHardware(), MPCHardware()
    now = [0.0]

    class Clock:
        def now(self):
            return Time(nanoseconds=int(now[0] * 1e9))
    mpc.get_clock = lambda: Clock()
    sent, results = [], []
    mpc.cmd_pub.publish = lambda msg: sent.append((msg.linear.x, msg.angular.z))
    mpc.result_pub.publish = lambda msg: results.append(json.loads(msg.data))

    tx, ty, tth = W.START
    ox = oy = oth = 0.0
    va = wa = 0.0
    bias = np.zeros(3)

    def loc_msg():
        nonlocal bias
        bias = np.clip(0.97 * bias + rng.normal(0, 0.004, 3), [-0.02, -0.02, -0.026], [0.02, 0.02, 0.026])
        msg = PoseWithCovarianceStamped()
        msg.pose.pose.position.x = tx + bias[0] + rng.normal(0, 0.008)
        msg.pose.pose.position.y = ty + bias[1] + rng.normal(0, 0.008)
        msg.pose.pose.orientation = W.quat(tth + bias[2] + rng.normal(0, 0.008))
        return msg

    goals = list(FIXED_GOALS)
    while n_random > 0:
        gx, gy = rng.uniform(-0.7, 0.7), rng.uniform(-0.78, 0.78)
        g = planner.world_to_grid(gx, gy)
        if planner.inside(*g) and not planner.lethal(*g) and planner.clearance[g[1], g[0]] >= planner.turn_clearance:
            goals.insert(-1, (gx, gy, rng.uniform(-m.pi, m.pi)))
            n_random -= 1

    rows, traj, t = [], [], 0.0
    for k, (gx, gy, gyaw) in enumerate(goals):
        planner.current_pose = (tx, ty)
        t_plan = time.perf_counter()
        pts, why = planner.plan((tx, ty), (gx, gy))
        plan_ms = 1000 * (time.perf_counter() - t_plan)
        row = dict(drivetrain=drivetrain, seed=seed, goal_no=k, goal_x=gx, goal_y=gy,
                   goal_yaw_deg=m.degrees(gyaw), plan_ms=plan_ms,
                   straight_m=m.hypot(gx - tx, gy - ty))
        if pts is None:
            rows.append(dict(row, status='plan_failed', reason=why))
            continue
        path = Path()
        path.header.frame_id = 'map'
        for x, y in pts:
            ps = PoseStamped()
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        path.poses[-1].pose.orientation = W.quat(gyaw)
        mpc.odom_cb(W.odom_msg(ox, oy, oth, va, wa))
        mpc.loc_cb(loc_msg())
        mpc.path_cb(path)
        ref = mpc.ref
        pending, cmd, step, t0 = [], (0.0, 0.0), 0, t
        min_clr, gap, xte, driven = 9.0, False, [], 0.0
        while mpc.mode != 'idle' and t - t0 < 90:
            step += 1
            now[0] = t
            if step % 5 == 0:
                mpc.odom_cb(W.odom_msg(ox, oy, oth, va * 1.03, wa * 1.02))      # 10 Hz
            if step % 10 == 0:
                mpc.loc_cb(loc_msg())                                       # 5 Hz
            if step % 5 == 0:
                n = len(sent)
                mode = mpc.mode
                mpc.tick()
                if len(sent) > n:
                    pending.append((t + dt_cfg['lat'], sent[-1]))
                if mode == 'track':
                    rx, ry = ref.eval(ref.find_closest_s(tx, ty, mpc.s, window=0.3))
                    xte.append(m.hypot(tx - rx, ty - ry))
            while pending and pending[0][0] <= t:
                cmd = pending.pop(0)[1]
            vl, vr = cmd[0] - cmd[1] * W.TRACK / 2, cmd[0] + cmd[1] * W.TRACK / 2
            vl, vr = (0.0 if abs(u) < dt_cfg['stick'] else max(-W.WHEEL_V_MAX, min(W.WHEEL_V_MAX, u)) for u in (vl, vr))
            va += ((vl + vr) / 2 - va) * SIM_DT / dt_cfg['tau']
            wa += ((vr - vl) / W.TRACK - wa) * SIM_DT / dt_cfg['tau']
            tx += va * SIM_DT * m.cos(tth)
            ty += va * SIM_DT * m.sin(tth)
            tth += wa * SIM_DT
            driven += abs(va) * SIM_DT
            ox += va * 1.03 * SIM_DT * m.cos(oth)
            oy += va * 1.03 * SIM_DT * m.sin(oth)
            oth += (wa * 1.02 + 0.005) * SIM_DT
            min_clr = min(min_clr, W.footprint_clearance(tx, ty, tth))
            gap |= m.hypot(tx - W.GAP_CENTRE[0], ty - W.GAP_CENTRE[1]) < 0.06
            if traj_out and step % 10 == 0:
                traj.append((k, tx, ty, tth))
            t += SIM_DT
        res = results[-1] if results else {}
        err = m.hypot(tx - gx, ty - gy)
        yerr = abs(m.degrees(W.wrap(tth - gyaw)))
        ok = mpc.mode == 'idle' and res.get('result') == 'reached' and min_clr > 0
        rows.append(dict(
            row, status='reached' if ok else 'failed', time_s=t - t0, path_m=ref.total_length, driven_m=driven,
            end_err_cm=100 * err, end_yaw_err_deg=yerr, xte_rms_cm=100 * m.sqrt(np.mean(np.square(xte))) if xte else 0,
            xte_max_cm=100 * max(xte) if xte else 0, min_clearance_cm=100 * min_clr, through_gap=gap,
            spot_turn_reversals=res.get('spot_turn_reversals'), solve_ms_median=res.get('solve_ms_median'),
            solve_ms_p95=res.get('solve_ms_p95'), solve_ms_max=res.get('solve_ms_max'),
            est_end_err_cm=100 * res['pos_err_m'] if res.get('pos_err_m') is not None else None,
            **{f'{k_}_s': v for k_, v in res.get('mode_s', {}).items()},
            path=[list(p) for p in pts] if traj_out else None))
    rclpy.shutdown()
    return rows, traj


def plot(rows, traj, costmap_planner_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    # trajectories of one run
    fig, ax = plt.subplots(figsize=(6.4, 6.6))
    W.draw_arena(ax)
    cols = plt.cm.tab10.colors
    sel = [r for r in rows if r.get('path')]
    for r in sel:
        c = cols[r['goal_no'] % 10]
        p = np.array(r['path'])
        ax.plot(p[:, 0], p[:, 1], ls='--', lw=1, color=c, alpha=0.7)
        tr = np.array([(x, y) for k, x, y, _ in traj if k == r['goal_no']])
        if len(tr):
            ax.plot(tr[:, 0], tr[:, 1], lw=1.8, color=c, label=f"goal {r['goal_no'] + 1}: {r['end_err_cm']:.1f} cm, {r['end_yaw_err_deg']:.1f}°")
        ax.annotate('', xy=(r['goal_x'] + 0.12 * m.cos(m.radians(r['goal_yaw_deg'])), r['goal_y'] + 0.12 * m.sin(m.radians(r['goal_yaw_deg']))),
                    xytext=(r['goal_x'], r['goal_y']), arrowprops=dict(arrowstyle='->', color=c, lw=1.5))
    ax.plot(*W.START[:2], 'o', color='#2a7')
    ax.legend(fontsize=7, loc='lower right', title='driven (solid) vs A* path (dashed)', title_fontsize=7)
    ax.set_title('Closed-loop navigation, nominal drivetrain, seed 0')
    fig.tight_layout()
    fig.savefig(os.path.join(W.FIGURES, 'nav_trajectories.png'), dpi=130)
    plt.close(fig)

    ok = [r for r in rows if r['status'] == 'reached']
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.8))
    for i, d in enumerate(W.DRIVETRAINS):
        rr = [r for r in ok if r['drivetrain'] == d]
        axs[0].scatter([r['end_err_cm'] for r in rr], [r['end_yaw_err_deg'] for r in rr], s=14, alpha=0.7, label=d)
        axs[1].hist([r['min_clearance_cm'] for r in rr], bins=np.arange(0, 30, 1.5), histtype='step', lw=1.5, label=d)
    axs[0].set_xlabel('final position error [cm]')
    axs[0].set_ylabel('final heading error [deg]')
    axs[0].set_title('Goal accuracy (true pose)')
    axs[0].legend(fontsize=8)
    axs[1].set_xlabel('closest approach of the robot square to any obstacle [cm]')
    axs[1].set_ylabel('goals')
    axs[1].set_title('Safety margin per goal')
    axs[1].legend(fontsize=8)
    st = [r['solve_ms_median'] for r in ok if r.get('solve_ms_median')]
    st95 = [r['solve_ms_p95'] for r in ok if r.get('solve_ms_p95')]
    axs[2].hist(st, bins=25, alpha=0.7, label='median per goal')
    axs[2].hist(st95, bins=25, alpha=0.5, label='95th percentile per goal')
    axs[2].axvline(100, color='r', ls='--', lw=1)
    axs[2].text(99, axs[2].get_ylim()[1] * 0.9, '100 ms control period', color='r', ha='right', fontsize=8)
    axs[2].set_xlabel('MPC solve time [ms]')
    axs[2].set_title('Solver timing (this PC)')
    axs[2].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(W.FIGURES, 'nav_accuracy_safety_timing.png'), dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=5)
    ap.add_argument('--random-goals', type=int, default=5)
    ap.add_argument('--jobs', type=int, default=4, help='parallel simulations (each ~300 MB, 1 core)')
    ap.add_argument('--worker', nargs=3)
    a = ap.parse_args()

    if a.worker:
        d, seed, out = a.worker
        rows, traj = worker(d, int(seed), a.random_goals, traj_out=(d == 'nominal' and seed == '0'))
        with open(out, 'w') as f:
            json.dump(dict(rows=rows, traj=traj), f)
        return

    tmp = os.path.join(W.RESULTS, '.nav_tmp')
    os.makedirs(tmp, exist_ok=True)
    jobs = [(d, s) for d in W.DRIVETRAINS for s in range(a.seeds)]
    procs, rows, traj = [], [], []
    t_start = time.time()
    for i, (d, s) in enumerate(jobs):
        while len([p for p in procs if p.poll() is None]) >= a.jobs:
            time.sleep(0.5)
        out = os.path.join(tmp, f'{d}_{s}.json')
        env = dict(os.environ, EVAL_ROS_DOMAIN_ID=str(150 + i % 60),   # one DDS domain per worker
                   OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')   # 1 core each
        with open(out + '.log', 'w') as log:
            procs.append(subprocess.Popen([sys.executable, __file__, '--random-goals', str(a.random_goals),
                                           '--worker', d, str(s), out], env=env, preexec_fn=lambda: os.nice(15),
                                          stdout=subprocess.DEVNULL, stderr=log))
    for p in procs:
        p.wait()
    for d, s in jobs:
        out = os.path.join(tmp, f'{d}_{s}.json')
        if not os.path.exists(out):
            sys.exit(f'worker {d} seed {s} failed:\n' + open(out + '.log').read()[-3000:])
        os.remove(out + '.log')
        with open(out) as f:
            res = json.load(f)
        rows += res['rows']
        traj += res['traj']
        os.remove(os.path.join(tmp, f'{d}_{s}.json'))
    os.rmdir(tmp)
    print(f'{len(rows)} goals simulated in {time.time() - t_start:.0f} s')

    plot(rows, traj, None)
    keys = [k for k in rows[0] if k != 'path']
    keys += sorted({k for r in rows for k in r if k not in keys and k != 'path'})
    with open(os.path.join(W.RESULTS, 'navigation_goals.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, keys, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})

    def stat(rr, key, fn):
        v = [r[key] for r in rr if r.get(key) is not None]
        return fn(v) if v else float('nan')

    p50 = lambda v: float(np.median(v))   # noqa: E731
    p95 = lambda v: float(np.percentile(v, 95))   # noqa: E731
    tbl = []
    for d, cfg in W.DRIVETRAINS.items():
        rr = [r for r in rows if r['drivetrain'] == d]
        ok = [r for r in rr if r['status'] == 'reached']
        tbl.append([
            f"**{d}** ({cfg['lat'] * 1000:.0f} ms delay, τ = {cfg['tau'] * 1000:.0f} ms, stiction {cfg['stick'] * 100:.0f} cm/s)",
            f'{len(ok)}/{len(rr)}',
            f"{stat(ok, 'end_err_cm', p50):.1f} / {stat(ok, 'end_err_cm', max):.1f}",
            f"{stat(ok, 'end_yaw_err_deg', p50):.1f} / {stat(ok, 'end_yaw_err_deg', max):.1f}",
            f"{stat(ok, 'xte_rms_cm', p50):.1f} / {stat(ok, 'xte_max_cm', max):.1f}",
            f"{stat(rr, 'min_clearance_cm', min):.1f}",
            f"{sum(bool(r.get('through_gap')) for r in ok)}",
            f"{stat(ok, 'time_s', p50):.1f} / {stat(ok, 'time_s', max):.1f}",
            f"{stat(ok, 'spot_turn_reversals', max):.0f}",
        ])
    ok = [r for r in rows if r['status'] == 'reached']
    eff = [r['straight_m'] / r['path_m'] for r in ok if r['path_m'] > 0.05]
    drv = [r['driven_m'] / r['path_m'] for r in ok if r['path_m'] > 0.05]
    fails = [r for r in rows if r['status'] != 'reached']
    md = f"""## 2. Navigation: A* + MPC (closed-loop simulation)

{len(rows)} goals: {a.seeds} seeds × {len(FIXED_GOALS) + a.random_goals} goals × {len(W.DRIVETRAINS)} drivetrain
models. Fixed goals include passes through the 45.6 cm gap between the cylinders and final
headings ~180° from the arrival direction; the rest are random reachable poses. Errors are
measured on the **true** simulated pose; the controller only sees the noisy, biased localization
estimate. Cells show median / worst.

{W.md_table(['Drivetrain model', 'Goals reached', 'Final position error [cm]', 'Final heading error [°]',
             'Cross-track error RMS / max [cm]', 'Closest approach to obstacle [cm]', 'Passes through gap',
             'Time to goal [s]', 'Max direction changes in on-the-spot turns, per goal'], tbl)}

| Planner / controller | Value |
|---|---|
| A* planning time (2 cm grid, 92×100 cells) | median {stat(rows, 'plan_ms', p50):.0f} ms, worst {stat(rows, 'plan_ms', max):.0f} ms |
| Path length / straight-line distance | median {1 / np.median(eff):.2f}× (detours around obstacles) |
| Distance driven / planned path length | median {np.median(drv):.2f} |
| MPC solve time (IPOPT, N = 15, this PC) | median {stat(ok, 'solve_ms_median', p50):.1f} ms, 95th pct {stat(ok, 'solve_ms_p95', p95):.1f} ms, worst {stat(ok, 'solve_ms_max', max):.1f} ms (budget 100 ms) |
| Collisions | {sum(r.get('min_clearance_cm', 1) <= 0 for r in rows)} |
| Failed goals | {len(fails)}{''.join(f"; {r['drivetrain']} seed {r['seed']} goal {r['goal_no']}: {r['status']}" for r in fails)} |

![Trajectories](figures/nav_trajectories.png)
![Accuracy, safety and timing](figures/nav_accuracy_safety_timing.png)
"""
    with open(os.path.join(W.RESULTS, 'navigation.md'), 'w') as f:
        f.write(md)
    print(md)


if __name__ == '__main__':
    main()
