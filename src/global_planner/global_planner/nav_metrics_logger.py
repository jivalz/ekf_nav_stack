"""Record navigation metrics from real runs, for the documentation.

Run it next to nav_hardware.launch.py (or launch with metrics:=true). For every goal it writes:

  <output_dir>/<session>/goals.csv        one row per goal: result, time, end error (as estimated by
                                          the EKF), path vs driven length, cross-track error, MPC solve
                                          times, turn reversals, ... plus empty measured_* columns for
                                          a tape-measured final pose (true error, filled in by hand)
  <output_dir>/<session>/trajectory.csv   EKF pose + 1-sigma at 5 Hz, tagged with the goal number
  <output_dir>/<session>/paths.csv        the A* path of every goal

`python3 src/evaluation/eval_hardware_runs.py <session dir>` turns these into tables and plots.
"""
import csv
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

GOAL_FIELDS = [
    'goal_no', 'result', 'reason', 'time_s',
    'goal_x', 'goal_y', 'goal_yaw_deg', 'start_x', 'start_y', 'start_yaw_deg',
    'final_x', 'final_y', 'final_yaw_deg', 'pos_err_cm', 'yaw_err_deg',
    'path_m', 'driven_m', 'turned_deg', 'xte_rms_cm', 'xte_max_cm',
    'solve_ms_median', 'solve_ms_p95', 'solve_ms_max', 'mpc_solves', 'spot_turn_reversals',
    'track_s', 'turn_s', 'approach_s', 'align_s', 'turn_lead_s',
    'final_std_x_cm', 'final_std_y_cm', 'final_std_yaw_deg',
    'measured_final_x', 'measured_final_y', 'measured_final_yaw_deg',
]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cm(v):
    return '' if v is None else round(100.0 * v, 2)


def deg(v):
    return '' if v is None else round(math.degrees(v), 2)


class NavMetricsLogger(Node):

    def __init__(self):
        super().__init__('nav_metrics_logger')
        default_dir = os.path.expanduser('~/ekf_nav_stack/src/evaluation/hardware_runs')
        self.declare_parameter('output_dir', default_dir)
        out = os.path.join(self.get_parameter('output_dir').value, time.strftime('run_%Y%m%d_%H%M%S'))
        os.makedirs(out, exist_ok=True)
        self.dir = out

        self.goal_no = 0
        self.path_ends = {}          # goal_no -> (x, y) of its path end, to label /nav_result
        self.last_std = (None, None, None)
        self.t0 = time.monotonic()
        self.results = []

        self.goal_f = open(os.path.join(out, 'goals.csv'), 'w', newline='')
        self.goal_w = csv.DictWriter(self.goal_f, GOAL_FIELDS)
        self.goal_w.writeheader()
        self.traj_f = open(os.path.join(out, 'trajectory.csv'), 'w', newline='')
        self.traj_w = csv.writer(self.traj_f)
        self.traj_w.writerow(['t', 'goal_no', 'x', 'y', 'yaw', 'std_x', 'std_y', 'std_yaw'])
        self.path_f = open(os.path.join(out, 'paths.csv'), 'w', newline='')
        self.path_w = csv.writer(self.path_f)
        self.path_w.writerow(['goal_no', 'x', 'y'])

        self.create_subscription(PoseWithCovarianceStamped, '/filtered_odom', self.pose_cb, 10)
        self.create_subscription(Path, '/planned_path', self.path_cb, 10)
        self.create_subscription(String, '/nav_result', self.result_cb, 10)
        self.get_logger().info(f'Logging navigation metrics to {out}')

    def pose_cb(self, msg):
        c = msg.pose.covariance
        self.last_std = tuple(math.sqrt(max(v, 0.0)) for v in (c[0], c[7], c[35]))
        p = msg.pose.pose
        self.traj_w.writerow([round(time.monotonic() - self.t0, 3), self.goal_no,
                              round(p.position.x, 4), round(p.position.y, 4), round(yaw_of(p.orientation), 4),
                              *[round(v, 5) for v in self.last_std]])

    def path_cb(self, msg):
        self.goal_no += 1
        if msg.poses:
            e = msg.poses[-1].pose.position
            self.path_ends[self.goal_no] = (e.x, e.y)
        for ps in msg.poses:
            self.path_w.writerow([self.goal_no, round(ps.pose.position.x, 4), round(ps.pose.position.y, 4)])
        self.path_f.flush()

    def result_cb(self, msg):
        r = json.loads(msg.data)
        g, st, fi, ms = r.get('goal') or [], r.get('start') or [], r.get('final') or [], r.get('mode_s', {})
        # a preempted goal reports after the next path has already arrived: match by goal position
        goal_no = self.goal_no
        if g:
            for n in sorted(self.path_ends, reverse=True):
                if math.hypot(self.path_ends[n][0] - g[0], self.path_ends[n][1] - g[1]) < 0.005:
                    goal_no = n
                    break
        row = {
            'goal_no': goal_no, 'result': r['result'], 'reason': r['reason'], 'time_s': r['time_s'],
            'goal_x': g[0] if g else '', 'goal_y': g[1] if g else '',
            'goal_yaw_deg': deg(g[2]) if len(g) > 2 else '',
            'start_x': st[0] if st else '', 'start_y': st[1] if st else '', 'start_yaw_deg': deg(st[2]) if st else '',
            'final_x': fi[0] if fi else '', 'final_y': fi[1] if fi else '', 'final_yaw_deg': deg(fi[2]) if fi else '',
            'pos_err_cm': cm(r.get('pos_err_m')), 'yaw_err_deg': r.get('yaw_err_deg') or '',
            'path_m': r['path_m'], 'driven_m': r['driven_m'], 'turned_deg': r['turned_deg'],
            'xte_rms_cm': cm(r.get('xte_rms_m')), 'xte_max_cm': cm(r.get('xte_max_m')),
            'solve_ms_median': r.get('solve_ms_median') or '', 'solve_ms_p95': r.get('solve_ms_p95') or '',
            'solve_ms_max': r.get('solve_ms_max') or '', 'mpc_solves': r['mpc_solves'],
            'spot_turn_reversals': r['spot_turn_reversals'],
            'track_s': ms.get('track', 0.0), 'turn_s': ms.get('turn', 0.0),
            'approach_s': ms.get('approach', 0.0), 'align_s': ms.get('align', 0.0),
            'turn_lead_s': r.get('turn_lead_s', ''),
            'final_std_x_cm': cm(self.last_std[0]), 'final_std_y_cm': cm(self.last_std[1]),
            'final_std_yaw_deg': deg(self.last_std[2]),
        }
        self.goal_w.writerow(row)
        for f in (self.goal_f, self.traj_f):
            f.flush()
        self.results.append(row)
        reached = [x for x in self.results if x['result'] == 'reached']
        self.get_logger().info(
            f"Goal {goal_no}: {r['result']} in {r['time_s']:.1f} s, end error {row['pos_err_cm']} cm / "
            f"{row['yaw_err_deg']} deg, cross-track RMS {row['xte_rms_cm']} cm | "
            f'{len(reached)}/{len(self.results)} goals reached so far')

    def destroy_node(self):
        for f in (self.goal_f, self.traj_f, self.path_f):
            f.close()
        print(f'Saved {len(self.results)} goal(s) in {self.dir}', flush=True)
        try:
            super().destroy_node()
        except (KeyboardInterrupt, RCLError):
            pass   # second Ctrl-C from launch; the CSV files are already closed


def main(args=None):
    rclpy.init(args=args)
    node = NavMetricsLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass   # Ctrl-C / launch shutdown: files are closed below
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
