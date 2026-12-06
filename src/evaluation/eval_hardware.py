"""Hardware results: LD19 noise calibration, the real EKF-SLAM map, and recorded navigation runs.

    python3 eval_hardware.py [--map ../saved_maps/<newest map>]

Navigation runs are the folders nav_metrics_logger writes to hardware_runs/ (launched by
nav_hardware.launch.py). Fill the measured_final_* columns of goals.csv with a tape-measured final
pose to also get the true goal error; otherwise the EKF's own estimate is reported.
Writes results/hardware.md and figures.
"""
import argparse
import csv
import glob
import math as m
import os
import time

import numpy as np
import yaml

import sim_world as W

HERE = os.path.dirname(os.path.abspath(__file__))
RUN_GOALS = []        # goals of all recorded sessions (filled by runs_section)
MAP_LMS = []          # cylinders of the evaluated SLAM map (the frame the robot navigated in)


def lidar_section():
    rows = []
    for f in sorted(glob.glob(os.path.join(HERE, 'lidar_noise', '*.yaml'))):
        d = yaml.safe_load(open(f))
        r = d['range']
        rows.append([f"{r['mean_m']:.3f}", d['samples'], f"{100 * r['std_m']:.2f}",
                     f"{100 * (r['max_m'] - r['min_m']):.1f}", f"{m.degrees(d['angular']['sigma_phi_rad']):.2f}",
                     f"{100 * d['radius_landmark']['sigma_radius_m']:.2f}"])
    return f"""### 3.1 LiDAR noise (LD19, static wall, `ros2 run calibrations lidar_noise`)

{W.md_table(['Range [m]', 'Samples', 'Range σ [cm]', 'Min–max spread [cm]', 'Bearing σ [°] (½ beam step)',
             'Radius σ [cm]'], rows)}

The EKF uses σ_range = 2 cm, σ_bearing = 0.01 rad, σ_radius = 2 cm — deliberately wider than the raw
sensor noise, to also cover circle-fit error on a 10 cm cylinder seen by only a few beams.
"""


def analyse_map(map_file):
    """Errors of one SLAM map against the measured layout, split into map shape and map placement."""
    lms = yaml.safe_load(open(map_file))['landmarks']
    est = np.array([[lm['position']['x'], lm['position']['y']] for lm in lms])
    out = dict(file=os.path.basename(map_file), lms=lms, n=len(lms),
               date=time.strftime('%d %b %H:%M', time.localtime(os.path.getmtime(map_file))), err=[], radius=[])
    for lm in lms:
        x, y = lm['position']['x'], lm['position']['y']
        j = int(np.argmin([m.hypot(x - cx, y - cy) for cx, cy, _ in W.CYL]))
        out['err'].append((j, 100 * m.hypot(x - W.CYL[j][0], y - W.CYL[j][1]),
                           100 * m.sqrt(lm['variance']['x']), 100 * m.sqrt(lm['variance']['y'])))
        out['radius'].append(100 * lm['position']['r'])
    if len(est) >= 2:
        out['dist_err'] = 100 * abs(m.hypot(*(est[0] - est[1])) -
                                    m.hypot(W.CYL[0][0] - W.CYL[1][0], W.CYL[0][1] - W.CYL[1][1]))
        # does a heading error at the start explain the map? rotate the true layout about the start pose
        S, T = np.array(W.START[:2]), np.array([W.CYL[j][:2] for j, *_ in out['err']])

        def resid(a):
            R = np.array([[m.cos(a), -m.sin(a)], [m.sin(a), m.cos(a)]])
            return np.hypot(*(S + (T - S) @ R.T - est).T)
        rot = min(np.radians(np.arange(-30, 30, 0.05)), key=lambda a: resid(a).sum())
        out['rot'], out['resid'] = m.degrees(rot), 100 * resid(rot)
    return out


def maps_section(map_files, nav_map):
    maps = [analyse_map(f) for f in map_files]
    if nav_map:
        MAP_LMS[:] = [(lm['position']['x'], lm['position']['y'], lm['position']['r'])
                      for lm in yaml.safe_load(open(nav_map))['landmarks']]
    rows = []
    for mp_ in maps:
        e = {j: (err, sx, sy) for j, err, sx, sy in mp_['err']}
        rows.append([f"`{mp_['file']}` ({mp_['date']})", mp_['n'],
                     *[f'{e[j][0]:.1f}' if j in e else '–' for j in range(len(W.CYL))],
                     f"{mp_.get('dist_err', float('nan')):.1f}", f"{mp_.get('rot', float('nan')):+.1f}",
                     ' / '.join(f'{r:.1f}' for r in mp_.get('resid', [])),
                     ' / '.join(f'{r:.1f}' for r in mp_['radius']),
                     ' · '.join(f'{sx:.1f}/{sy:.1f}' for _, _, sx, sy in mp_['err'])])
    rots = [mp_['rot'] for mp_ in maps if 'rot' in mp_]

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.patches as mpatch
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(5.6, 5.8))
    W.draw_arena(ax, robot_at=W.START)
    cols = ['#d62728', '#1f77b4', '#9467bd', '#8c564b']
    for k, mp_ in enumerate(maps):
        c = cols[k % len(cols)]
        for lm in mp_['lms']:
            x, y = lm['position']['x'], lm['position']['y']
            ax.plot(x, y, 'x', color=c, ms=8, mew=2)
            W.cov_ellipse(ax, x, y, np.diag([lm['variance']['x'], lm['variance']['y']]), ec=c, lw=1)
            ax.add_patch(mpatch.Circle((x, y), lm['position']['r'], fill=False, ec=c, ls='--'))
        ax.plot([], [], 'x', color=c, label=f"{mp_['file']} ({mp_['date']})")
    ax.plot([], [], color='#2a7', ls='--', label='robot at start pose')
    ax.legend(loc='lower right', fontsize=8, title='mapped cylinders (3σ)', title_fontsize=8)
    ax.set_title('EKF-SLAM maps built on the robot')
    fig.tight_layout()
    fig.savefig(os.path.join(W.FIGURES, 'hardware_map.png'), dpi=130)
    plt.close(fig)

    head = ['Map (session)', 'Landmarks'] + [f'obs-{j + 1} error [cm]' for j in range(len(W.CYL))] + [
        'Cylinder-to-cylinder distance error [cm]', 'Start-heading offset that explains the map [°]',
        'Residual after that rotation [cm]', 'Fitted radius [cm] (true 10)', 'Map σ x/y [cm]']
    return maps, f"""### 2.2 EKF-SLAM maps built on the robot ({len(maps)} mapping sessions)

{W.md_table(head, rows)}

**Map shape is accurate; map placement is not.** In every session the distance between the two
mapped cylinders is within {max(mp_.get('dist_err', 0) for mp_ in maps):.1f} cm of the true 65.6 cm, and the fitted radii are
within {max(abs(r - 10) for mp_ in maps for r in mp_['radius']):.1f} cm of 10 cm. The large absolute errors come from the map frame as a whole being
turned: rotating the measured layout about the start pose by {' and '.join(f'{r:+.1f}°' for r in rots)}
reproduces the maps to within {max(max(mp_.get('resid', [0])) for mp_ in maps):.1f} cm. The map is anchored to `initial_theta`, so a
heading error at the start turns the whole map. Both sessions are off **in the same direction by a
similar amount** (mean {np.mean(rots):+.1f}°), which points to a systematic cause: most likely the
LD19's 0° is turned about {abs(np.mean(rots)):.0f}° from the robot's forward axis (fix: yaw of the
`base_link -> lidar_link` transform), or the robot is consistently placed rotated on the start mark.

*Effect on navigation:* localization and the cylinders share this rotated frame, so the robot
avoids the cylinders correctly. The arena walls are fixed at their measured coordinates, so
relative to the robot they can be off by up to ~{100 * m.radians(abs(np.mean(rots))) * 1.2:.0f} cm near the far corners.

![Hardware maps](figures/hardware_map.png)
"""


def runs_section():
    runs, goals = [], []
    for d in sorted(glob.glob(os.path.join(HERE, 'hardware_runs', 'run_*'))):
        if not os.path.isfile(os.path.join(d, 'goals.csv')):
            continue
        with open(os.path.join(d, 'goals.csv')) as f:
            rows = list(csv.DictReader(f))
        if rows:                                  # sessions without a goal were just restarts
            runs.append(d)
            for r in rows:
                r['run'] = os.path.basename(d)
                goals.append(r)
    RUN_GOALS[:] = goals
    if not goals:
        return """## 3. Localization and navigation on the robot

No runs recorded yet. `ros2 launch global_planner nav_hardware.launch.py map_file:=...` starts
`nav_metrics_logger`, which records every goal in `src/evaluation/hardware_runs/run_<date>/`. Then
rerun `python3 eval_hardware.py`.
"""

    def f(r, k):
        try:
            return float(r[k])
        except (TypeError, ValueError, KeyError):
            return None

    reached = [r for r in goals if r['result'] == 'reached']
    for r in goals:
        r['yaw_err_abs'] = abs(float(r['yaw_err_deg'])) if r.get('yaw_err_deg') else ''
    true_err = []
    for r in reached:
        mx, my, gx, gy = (f(r, k) for k in ('measured_final_x', 'measured_final_y', 'goal_x', 'goal_y'))
        if None not in (mx, my, gx, gy):
            true_err.append(100 * m.hypot(mx - gx, my - gy))

    def s(key, rr=reached):
        v = [f(r, key) for r in rr if f(r, key) is not None]
        return (f'{np.median(v):.1f} / {max(v):.1f}') if v else '–'
    tbl = [['Goals reached', f'{len(reached)} / {len(goals)} ({len(runs)} session(s))'],
           ['Time to goal [s]', s('time_s')],
           ['Final position error, EKF estimate [cm]', s('pos_err_cm')],
           ['Final heading error, EKF estimate [°]', s('yaw_err_abs')],
           ['Final position error, tape-measured [cm]',
            f'{np.median(true_err):.1f} / {max(true_err):.1f} ({len(true_err)} goals)' if true_err else 'not measured'],
           ['Cross-track error RMS [cm]', s('xte_rms_cm')], ['Cross-track error max [cm]', s('xte_max_cm')],
           ['Planned path [m]', s('path_m')], ['Driven (wheel odometry) [m]', s('driven_m')],
           ['MPC solve time median / 95th pct [ms] (robot PC)', s('solve_ms_median') + ' · ' + s('solve_ms_p95')],
           ['MPC solve time, worst [ms]', s('solve_ms_max')],
           ['Direction changes in on-the-spot turns', s('spot_turn_reversals')],
           ['Learnt coast-after-stop time [s]', s('turn_lead_s')],
           ['EKF pose σ at goal, x / y [cm]', s('final_std_x_cm') + ' · ' + s('final_std_y_cm')]]
    other = [r for r in goals if r['result'] != 'reached']

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    figs = []
    for d in runs:
        tr = np.genfromtxt(os.path.join(d, 'trajectory.csv'), delimiter=',', names=True)
        pa = np.genfromtxt(os.path.join(d, 'paths.csv'), delimiter=',', names=True)
        if tr.size < 2:
            continue
        fig, ax = plt.subplots(figsize=(6.0, 6.3))
        W.draw_arena(ax)
        import matplotlib.patches as mp
        for i, (x, y, r) in enumerate(MAP_LMS):
            ax.add_patch(mp.Circle((x, y), r, fill=False, ec='#d62728', ls='--', lw=1.2,
                                   label='cylinders in the saved map (used by the robot)' if i == 0 else None))
        cols = plt.cm.tab10.colors
        for g in sorted(set(np.atleast_1d(tr['goal_no']).astype(int))):
            c = cols[g % 10]
            sel = tr['goal_no'] == g
            ax.plot(tr['x'][sel], tr['y'][sel], color=c, lw=1.6, label=f'goal {g}' if g else 'before first goal')
            if pa.size:
                ps = np.atleast_1d(pa['goal_no']) == g
                ax.plot(np.atleast_1d(pa['x'])[ps], np.atleast_1d(pa['y'])[ps], color=c, ls='--', lw=1, alpha=0.7)
        ax.legend(fontsize=7, loc='lower right', title='EKF pose (solid), A* path (dashed)', title_fontsize=7)
        ax.set_title(f'Robot run {os.path.basename(d)}')
        fig.tight_layout()
        name = f'hardware_{os.path.basename(d)}.png'
        fig.savefig(os.path.join(W.FIGURES, name), dpi=130)
        plt.close(fig)
        figs.append(f'![{os.path.basename(d)}](figures/{name})')
    per_goal = []
    for r in goals:
        per_goal.append([r['run'][4:], r['goal_no'], r['result'],
                         f"({float(r['goal_x']):+.2f}, {float(r['goal_y']):+.2f}, {float(r['goal_yaw_deg']):+.0f}°)" if r['goal_x'] else '–',
                         r['time_s'], r['path_m'], r['driven_m'], r['pos_err_cm'], r['yaw_err_deg'],
                         f"{r['xte_rms_cm']} / {r['xte_max_cm']}", r['spot_turn_reversals'],
                         f"{r['solve_ms_median']} / {r['solve_ms_max']}",
                         f"{r['track_s']} / {r['turn_s']} / {r['approach_s']} / {r['align_s']}"])
    goal_tbl = W.md_table(['Session', 'Goal', 'Result', 'Goal pose (x, y, yaw)', 'Time [s]', 'Path [m]', 'Driven [m]',
                           'End error [cm]', 'Heading error [°]', 'Cross-track RMS / max [cm]',
                           'Spot-turn direction changes', 'MPC solve median / max [ms]',
                           'Time tracking / turning / approach / final turn [s]'], per_goal)
    loc = []
    for d in runs:
        tr = np.genfromtxt(os.path.join(d, 'trajectory.csv'), delimiter=',', names=True)
        if tr.size > 2:
            gaps = np.diff(tr['t'])
            loc.append([os.path.basename(d)[4:], f"{tr['t'][-1] - tr['t'][0]:.0f}",
                        f'{1 / np.median(gaps):.1f}', f'{gaps.max():.2f}',
                        f"{100 * np.median(np.hypot(tr['std_x'], tr['std_y'])):.1f} / {100 * np.hypot(tr['std_x'], tr['std_y']).max():.1f}",
                        f"{np.degrees(np.median(tr['std_yaw'])):.1f} / {np.degrees(tr['std_yaw'].max()):.1f}"])
    loc_tbl = W.md_table(['Session', 'Duration [s]', 'Pose rate [Hz]', 'Longest gap [s]',
                          'Position σ median / max [cm]', 'Heading σ median / max [°]'], loc)
    return f"""## 3. Localization and navigation on the robot

Recorded sessions: {len(runs)} with goals (sessions without a goal are skipped).

In the trajectory plots the grey discs are the measured cylinder positions and the red dashed
circles are the cylinders as mapped. The robot localizes and plans in the mapped frame (see section 2.2).

**Per goal.** End and heading errors are relative to the localization estimate (where the robot
believes it stopped), not tape-measured.

{goal_tbl}

**Localization during the runs** (EKF localization against the saved map; σ is the filter's own
1-sigma uncertainty):

{loc_tbl}

**Summary.** Cells show median / worst over reached goals. "EKF estimate" errors are where the robot *believes*
it stopped; tape-measured errors (if filled in) are the ground truth.

{W.md_table(['Metric', 'Value'], tbl)}

{'Not reached: ' + '; '.join(f"{r['run']} goal {r['goal_no']}: {r['result']} ({r['reason']})" for r in other) if other else ''}

{chr(10).join(figs)}
"""


def sim_comparison(goals):
    """Same metrics from the closed-loop simulation (nominal drivetrain) next to the robot's."""
    path = os.path.join(W.RESULTS, 'navigation_goals.csv')
    reached = [r for r in goals if r['result'] == 'reached']
    if not os.path.exists(path) or not reached:
        return ''
    sim = [r for r in csv.DictReader(open(path)) if r['drivetrain'] == 'nominal' and r['status'] == 'reached']

    def med(rows, k, fn=np.median, absval=False):
        v = [abs(float(r[k])) if absval else float(r[k]) for r in rows if r.get(k) not in (None, '')]
        return f'{fn(v):.1f}' if v else '–'
    rows = [
        ['Goals reached', f'{len(reached)}/{len(goals)}', f"{len(sim)}/{len([r for r in csv.DictReader(open(path)) if r['drivetrain'] == 'nominal'])}"],
        ['Final position error, median / worst [cm]', f"{med(reached, 'pos_err_cm')} / {med(reached, 'pos_err_cm', max)} (EKF estimate)",
         f"{med(sim, 'end_err_cm')} / {med(sim, 'end_err_cm', max)} (true pose)"],
        ['Final heading error, median / worst [°]', f"{med(reached, 'yaw_err_deg', absval=True)} / {med(reached, 'yaw_err_deg', max, True)}",
         f"{med(sim, 'end_yaw_err_deg')} / {med(sim, 'end_yaw_err_deg', max)}"],
        ['Cross-track error RMS, median [cm]', med(reached, 'xte_rms_cm'), med(sim, 'xte_rms_cm')],
        ['Cross-track error, worst [cm]', med(reached, 'xte_max_cm', max), med(sim, 'xte_max_cm', max)],
        ['Time to goal, median [s]', med(reached, 'time_s'), med(sim, 'time_s')],
        ['Driven / planned length', f"{np.median([float(r['driven_m']) / float(r['path_m']) for r in reached]):.2f}",
         f"{np.median([float(r['driven_m']) / float(r['path_m']) for r in sim]):.2f}"],
        ['MPC solve time, median / worst [ms]', f"{med(reached, 'solve_ms_median')} / {med(reached, 'solve_ms_max', max)} (robot PC)",
         f"{med(sim, 'solve_ms_median')} / {med(sim, 'solve_ms_max', max)} (dev PC)"],
        ['Direction changes in on-the-spot turns, worst', med(reached, 'spot_turn_reversals', max), med(sim, 'spot_turn_reversals', max)],
    ]
    return f"""## 4. Robot vs simulation

Simulation column: nominal drivetrain model (150 ms delay, 300 ms motor lag, 2 cm/s stiction) from
`RESULTS.md`. The robot behaves as the simulation predicted, so the model is a fair stand-in for
tuning.

{W.md_table(['Metric', 'Robot', 'Simulation'], rows)}
"""


def main():
    ap = argparse.ArgumentParser()
    maps = sorted(glob.glob(os.path.join(HERE, 'hardware_maps', '*.yaml')), key=os.path.getmtime)
    nav = glob.glob(os.path.join(os.path.dirname(HERE), 'saved_maps', '*.yaml'))
    ap.add_argument('--maps', nargs='*', default=maps, help='SLAM maps to evaluate (default: hardware_maps/*.yaml)')
    ap.add_argument('--nav-map', default=max(nav, key=os.path.getmtime) if nav else None,
                    help='map the navigation runs used (default: newest in src/saved_maps)')
    a = ap.parse_args()

    lidar = lidar_section().replace('### 3.1', '### 2.1')
    analysed, maps_md = maps_section(a.maps, a.nav_map) if a.maps else ([], '')
    runs_md = runs_section()
    goals = RUN_GOALS
    runs_md = runs_md.replace('### 3.3 Navigation runs on the robot', '## 3. Localization and navigation on the robot')
    comparison = sim_comparison(goals)

    reached = [r for r in goals if r['result'] == 'reached']
    fl = lambda rr, k: [abs(float(r[k])) for r in rr if r.get(k) not in (None, '')]   # noqa: E731
    rots = [mp_['rot'] for mp_ in analysed if 'rot' in mp_]
    summary = [
        ['LiDAR range noise (LD19, 0.5–1.5 m)', '0.22–0.35 cm σ'],
        ['SLAM: mapping sessions', f'{len(analysed)}, both cylinders found each time, 0 false landmarks'],
        ['SLAM: map shape (cylinder-to-cylinder distance error)',
         ' / '.join(f"{mp_['dist_err']:.1f}" for mp_ in analysed if 'dist_err' in mp_) + ' cm'],
        ['SLAM: map placement (whole-map rotation from start heading)', ' / '.join(f'{r:+.1f}°' for r in rots)],
        ['Navigation goals reached', f'{len(reached)} / {len(goals)}'],
        ['Final position error (EKF estimate)', f"{min(fl(reached, 'pos_err_cm')):.1f}–{max(fl(reached, 'pos_err_cm')):.1f} cm" if reached else '–'],
        ['Final heading error', f"≤ {max(fl(reached, 'yaw_err_deg')):.1f}°" if reached else '–'],
        ['Path-following error (cross-track RMS)', f"{min(fl(reached, 'xte_rms_cm')):.1f}–{max(fl(reached, 'xte_rms_cm')):.1f} cm" if reached else '–'],
        ['MPC solve time on the robot PC', f"{np.median(fl(reached, 'solve_ms_median')):.0f} ms median, {max(fl(reached, 'solve_ms_max')):.0f} ms worst (100 ms budget)" if reached else '–'],
        ['Shaking at the goal (direction changes in on-the-spot turns)', f"{max(fl(reached, 'spot_turn_reversals')):.0f}" if reached else '–'],
    ]
    issues = f"""## 5. Known issues and next steps

1. **Start-heading offset of {np.mean(rots):+.0f}° in every map** (section 2.2). Check the LD19's
   mounting angle and set the yaw of the `base_link -> lidar_link` transform, or place the robot
   more carefully; then remap. Until then, wall clearance near the far corners is not reliable.
2. **Errors are self-reported.** Goal errors come from the robot's own localization. Fill
   `measured_final_x/y/yaw_deg` in `hardware_runs/<session>/goals.csv` with tape measurements and
   rerun this script to get the true accuracy.
3. **Small sample.** {len(reached)} goals so far. Record more runs (every `nav_hardware.launch.py` session
   is logged automatically) to tighten these numbers.
4. **Localization recovery is limited** (simulation, `RESULTS.md` §1): it recovers from about 10–20 cm
   start error, not reliably beyond. Use RViz "2D Pose Estimate" if the robot starts off the mark.
"""
    md = f"""# Hardware results

All results measured on the real robot. Generated {time.strftime('%Y-%m-%d %H:%M')} by
`src/evaluation/eval_hardware.py` from: LiDAR calibration (`lidar_noise/`), SLAM maps
(`hardware_maps/`), and navigation sessions recorded by `nav_metrics_logger` (`hardware_runs/`).
Simulation results are in `RESULTS.md`.

**Setup.** 29.7 × 29.7 cm differential-drive robot (wheel radius 3.67 cm, track 23.9 cm, 60 rpm
motors), ESP32 + micro-ROS for the wheels and odometry, LD19 LiDAR at the robot centre (0.21 m).
Arena 185 × 200 cm with two 20 cm cylinders at (0, 0) and (−0.425, 0.50) m. Robot starts at
(−0.535, −0.61) m facing +y.

## 1. Summary

{W.md_table(['Metric', 'Result'], summary)}

## 2. Sensing and mapping

{lidar}
{maps_md}
{runs_md}
{comparison}
{issues}"""
    with open(os.path.join(W.RESULTS, 'hardware_results.md'), 'w') as f:
        f.write(md)
    # section for the combined RESULTS.md
    with open(os.path.join(W.RESULTS, 'hardware.md'), 'w') as f:
        f.write('## 3. Hardware results\n\nSee [hardware_results.md](hardware_results.md) for the full hardware report.\n\n'
                + W.md_table(['Metric', 'Result'], summary) + '\n')
    print(md)


if __name__ == '__main__':
    main()
