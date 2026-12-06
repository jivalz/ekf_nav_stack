"""EKF-SLAM and EKF localization accuracy in simulation (ekfnode_hardware / ekflocnode_hardware).

The robot drives the SURVEY route (two laps, a reverse and a 180 deg spin) with biased wheel
odometry (+5 % distance, +4 % turn rate, 0.02 rad/s gyro drift, plus noise) and LD19-like scans.
Writes results/estimation.md, results/estimation_runs.csv and figures.

    python3 eval_estimation.py [--seeds 10]
"""
import argparse
import csv
import math as m
import os

import numpy as np

import sim_world as W

DT = 0.2


def make_node(kind, overrides=()):
    import rclpy
    args = ['--ros-args'] + [a for k, v in overrides for a in ('-p', f'{k}:={v}')]
    rclpy.init(args=args)
    if kind == 'slam':
        from ekfslam.ekfnode_hardware import ekfnode as N
    else:
        from ekfslam.ekflocnode_hardware import ekflocnode as N
    node = N()
    node.timer.cancel()
    return node


def close(node):
    import rclpy
    node.destroy_node()
    rclpy.shutdown()


def run_survey(kind, seed, overrides=()):
    """Drive the survey route; return per-step log and the node's final landmark map."""
    rng = np.random.default_rng(seed)
    node = make_node(kind, overrides)
    tx, ty, tth = W.START
    ox = oy = oth = 0.0
    log = []

    def step():
        node.odom_callback(W.odom_msg(ox, oy, oth))
        node.scan_callback(W.scan_msg(rng, tx, ty, tth))
        node.timer_callback()

    step()
    t = 0.0
    for v, w, dur in W.SURVEY:
        for _ in range(int(round(dur / DT))):
            tx += v * DT * m.cos(tth)
            ty += v * DT * m.sin(tth)
            tth += w * DT
            vo = v * 1.05 + rng.normal(0, 0.003)
            wo = w * 1.04 + 0.02 + rng.normal(0, 0.01)
            ox += vo * DT * m.cos(oth)
            oy += vo * DT * m.sin(oth)
            oth += wo * DT
            step()
            t += DT
            ex, ey, eth = node.state_matrix[0:3, 0]
            P = node.covar_matrix
            c, s = m.cos(W.START[2]), m.sin(W.START[2])
            drx, dry = W.START[0] + c * ox - s * oy, W.START[1] + s * ox + c * oy
            log.append(dict(t=t, tx=tx, ty=ty, tth=tth, ex=ex, ey=ey, eth=eth,
                            sx=m.sqrt(P[0, 0]), sy=m.sqrt(P[1, 1]), sth=m.sqrt(P[2, 2]),
                            ox=drx, oy=dry, oth=W.START[2] + oth, matched=len(node.matched_landmarks)))
    lms = []
    if kind == 'slam':
        n = (node.state_matrix.shape[0] - 3) // 3
        for i in range(n):
            j = 3 + 3 * i
            lms.append((*node.state_matrix[j:j + 3, 0], node.covar_matrix[j:j + 2, j:j + 2].copy()))
    close(node)
    return log, lms


def metrics(log):
    e = np.array([m.hypot(r['ex'] - r['tx'], r['ey'] - r['ty']) for r in log])
    eth = np.array([abs(W.wrap(r['eth'] - r['tth'])) for r in log])
    eo = np.array([m.hypot(r['ox'] - r['tx'], r['oy'] - r['ty']) for r in log])
    inside = np.mean([abs(r['ex'] - r['tx']) <= 3 * r['sx'] and abs(r['ey'] - r['ty']) <= 3 * r['sy'] and
                      abs(W.wrap(r['eth'] - r['tth'])) <= 3 * r['sth'] for r in log])
    return dict(pos_rmse_cm=100 * m.sqrt(np.mean(e ** 2)), pos_max_cm=100 * e.max(), pos_final_cm=100 * e[-1],
                hdg_rmse_deg=m.degrees(m.sqrt(np.mean(eth ** 2))), hdg_max_deg=m.degrees(eth.max()),
                odom_final_cm=100 * eo[-1], odom_max_cm=100 * eo.max(), within_3sigma_pct=100 * inside,
                matched_pct=100 * np.mean([r['matched'] > 0 for r in log]))


def landmark_metrics(lms):
    errs, false = [], 0
    for x, y, r, _ in lms:
        d = min(m.hypot(x - cx, y - cy) for cx, cy, _ in W.CYL)
        if d > 0.20:
            false += 1
        else:
            errs.append(d)
    return errs, false


def recovery_test(dx, dy, dth_deg, seed=0, seconds=10.0):
    """Localization started off the true pose: seconds until the error stays below 3 cm / 3 deg."""
    rng = np.random.default_rng(seed)
    x0, y0, th0 = W.START
    node = make_node('loc', [('initial_x', x0 + dx), ('initial_y', y0 + dy),
                             ('initial_theta', th0 + m.radians(dth_deg))])
    conv_t, t = None, 0.0
    for k in range(int(seconds / DT)):
        node.odom_callback(W.odom_msg(0.0, 0.0, 0.0))
        node.scan_callback(W.scan_msg(rng, x0, y0, th0))
        node.timer_callback()
        ex, ey, eth = node.state_matrix[0:3, 0]
        ok = m.hypot(ex - x0, ey - y0) < 0.03 and abs(m.degrees(W.wrap(eth - th0))) < 3
        if ok and conv_t is None:
            conv_t = t
        elif not ok:
            conv_t = None
        t += DT
    final = (100 * m.hypot(ex - x0, ey - y0), abs(m.degrees(W.wrap(eth - th0))))
    close(node)
    return conv_t, final


def plot_run(kind, log, lms, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.2), gridspec_kw=dict(width_ratios=[1, 1.25]))
    ax = axs[0]
    W.draw_arena(ax)
    ax.plot([r['tx'] for r in log], [r['ty'] for r in log], color='k', lw=1.5, label='ground truth')
    ax.plot([r['ox'] for r in log], [r['oy'] for r in log], color='#d62728', lw=1, ls='--', label='wheel odometry only')
    ax.plot([r['ex'] for r in log], [r['ey'] for r in log], color='#1f77b4', lw=1.2, label=f'EKF-{kind.upper()} estimate')
    for x, y, _, P in lms:
        ax.plot(x, y, 'x', color='#1f77b4', ms=8, mew=2)
        W.cov_ellipse(ax, x, y, P, ec='#1f77b4', lw=1)
    ax.plot(*W.START[:2], 'o', color='#2a7', label='start')
    ax.legend(loc='lower right', fontsize=8)
    ax.set_title('Trajectory' + (' and mapped landmarks (3σ)' if lms else ''))

    t = [r['t'] for r in log]
    e = [100 * m.hypot(r['ex'] - r['tx'], r['ey'] - r['ty']) for r in log]
    sig = [300 * m.hypot(r['sx'], r['sy']) for r in log]
    eo = [100 * m.hypot(r['ox'] - r['tx'], r['oy'] - r['ty']) for r in log]
    eth = [m.degrees(abs(W.wrap(r['eth'] - r['tth']))) for r in log]
    ax = axs[1]
    ax.plot(t, eo, color='#d62728', ls='--', lw=1, label='odometry-only position error')
    ax.plot(t, e, color='#1f77b4', lw=1.5, label='EKF position error')
    ax.plot(t, sig, color='#1f77b4', lw=0.8, ls=':', label='EKF 3σ bound (filter\'s own uncertainty)')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('position error [cm]')
    ax.set_ylim(0, max(max(e) * 2.2, 8))
    ax2 = ax.twinx()
    ax2.plot(t, eth, color='#ff7f0e', lw=0.8, alpha=0.8, label='EKF heading error')
    ax2.set_ylabel('heading error [deg]', color='#ff7f0e')
    ax2.set_ylim(0, max(max(eth) * 2.5, 5))
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc='upper left', fontsize=8)
    ax.set_title('Error over time')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=10)
    a = ap.parse_args()

    rows, lm_err, lm_count, false_lm = [], [], [], 0
    for kind in ('slam', 'loc'):
        for seed in range(a.seeds):
            log, lms = run_survey(kind, seed)
            r = dict(kind=kind, seed=seed, **metrics(log))
            if kind == 'slam':
                errs, f = landmark_metrics(lms)
                lm_err += errs
                lm_count.append(len(lms))
                false_lm += f
                r.update(landmarks=len(lms), false_landmarks=f,
                         lm_err_max_cm=100 * max(errs) if errs else float('nan'))
            rows.append(r)
            if seed == 0:
                plot_run(kind, log, lms, os.path.join(W.FIGURES, f'{kind}_seed0.png'))
            print(f"{kind} seed {seed}: pos RMSE {r['pos_rmse_cm']:.1f} cm, max {r['pos_max_cm']:.1f} cm, "
                  f"heading RMSE {r['hdg_rmse_deg']:.1f} deg, odom-only end {r['odom_final_cm']:.1f} cm")

    keys = sorted({k for r in rows for k in r})
    with open(os.path.join(W.RESULTS, 'estimation_runs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)

    rec = []
    for dx, dy, dth in [(0.10, 0.0, 5), (0.0, 0.15, -8), (0.14, 0.14, 10), (-0.2, 0.2, 15), (0.3, 0.2, 20)]:
        conv, (fe, fth) = recovery_test(dx, dy, dth)
        rec.append((f'{100 * m.hypot(dx, dy):.0f} cm, {dth:+d}°',
                    f'{conv:.1f} s' if conv is not None else 'not within 10 s', f'{fe:.1f} cm / {fth:.1f}°'))
        print('recovery', rec[-1])

    def agg(kind, key, fn=np.mean):
        return fn([r[key] for r in rows if r['kind'] == kind])

    tbl = []
    for label, key, unit in [('Position RMSE', 'pos_rmse_cm', 'cm'), ('Position error, worst moment', 'pos_max_cm', 'cm'),
                             ('Position error at end of run', 'pos_final_cm', 'cm'),
                             ('Heading RMSE', 'hdg_rmse_deg', '°'), ('Heading error, worst moment', 'hdg_max_deg', '°'),
                             ('Steps with error inside 3σ (consistency)', 'within_3sigma_pct', '%'),
                             ('Steps with ≥1 landmark matched', 'matched_pct', '%'),
                             ('Odometry-only position error at end', 'odom_final_cm', 'cm')]:
        tbl.append([label] + [f"{agg(k, key):.1f} (worst {agg(k, key, max if key != 'within_3sigma_pct' and key != 'matched_pct' else min):.1f}) {unit}"
                              for k in ('slam', 'loc')])
    n = a.seeds
    md = f"""## 1. State estimation (simulation)

Survey drive of {W.SURVEY and sum(d for *_, d in W.SURVEY):.0f} s (≈{sum(abs(v) * d for v, _, d in W.SURVEY):.1f} m, two laps around
obs-1, a reverse and a 180° spin), {n} random seeds each. Wheel odometry is deliberately biased
(+5 % distance, +4 % turn rate, 0.02 rad/s gyro drift) and the LiDAR model uses the measured LD19
noise (σ = {W.RANGE_STD * 100:.2f} cm) with {W.DROPOUT * 100:.0f} % dropped beams. Values are the mean over seeds
(worst seed in brackets).

{W.md_table(['Metric', 'EKF-SLAM', 'EKF localization (known map)'], tbl)}

**Mapping (EKF-SLAM).** Landmarks mapped per run: {min(lm_count)}–{max(lm_count)} (2 real cylinders),
false landmarks: {false_lm} in {n} runs. Landmark position error: mean {100 * np.mean(lm_err):.1f} cm,
worst {100 * max(lm_err):.1f} cm.

**Localization recovery** — localization started with the wrong pose while the robot stands at the
start mark (time until the error stays below 3 cm / 3°):

{W.md_table(['Initial pose error', 'Converged after', 'Error after 10 s'], rec)}

![SLAM run](figures/slam_seed0.png)
![Localization run](figures/loc_seed0.png)
"""
    with open(os.path.join(W.RESULTS, 'estimation.md'), 'w') as f:
        f.write(md)
    print('wrote results/estimation.md')


if __name__ == '__main__':
    main()
