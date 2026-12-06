#!/usr/bin/env python3
"""Path-tracking MPC (CasADi/IPOPT) for the differential-drive robot.

Pose at 10 Hz: the localization pose (/filtered_odom, 5 Hz, map frame) gives the map->odom
offset, which is applied to the latest wheel/gyro odometry (/odom1, 10 Hz). Commands go to the
ESP32 on /cmd_vel1. Limits respect each wheel's top speed: |v +- w*L/2| <= wheel_v_max.
"""
import json
import math
import time

import casadi as ca
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String

from global_planner.mpc_casadi import ReferencePath


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    """SE(2) a * b with poses (x, y, th)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


class HwReferencePath(ReferencePath):
    """ReferencePath with clean inputs: no duplicate points (splprep rejects them; the base class
    appends the last waypoint twice) and light smoothing so grid corners become gentle arcs."""

    def __init__(self, waypoints_xy, spacing=0.05, smoothing=2e-4):
        pts = [np.asarray(waypoints_xy[0], float)]
        for p in waypoints_xy[1:]:
            if np.hypot(*(np.asarray(p) - pts[-1])) > 0.01:
                pts.append(np.asarray(p, float))
        if len(pts) < 2:
            pts.append(pts[0] + [0.01, 0.0])
        # densify so every segment has interior points (needed for k=3 on short/straight paths)
        dense = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(1, int(np.ceil(np.hypot(*(b - a)) / spacing)))
            dense += [a + (b - a) * k / n for k in range(1, n + 1)]
        P = np.array(dense)
        if len(P) < 4:
            P = np.array([P[0] + (P[-1] - P[0]) * t for t in np.linspace(0, 1, 4)])

        from scipy.interpolate import CubicSpline, splev, splprep
        tck, _ = splprep([P[:, 0], P[:, 1]], s=smoothing * len(P), k=3)
        u = np.linspace(0, 1, max(200, len(P) * 10))
        xf, yf = splev(u, tck)
        # pin the end to the exact goal (smoothing may move it by millimetres)
        xf[-1], yf[-1] = P[-1]
        ds = np.hypot(np.diff(xf), np.diff(yf))
        keep = np.concatenate(([True], ds > 1e-6))
        xf, yf = np.asarray(xf)[keep], np.asarray(yf)[keep]
        self.s = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(xf), np.diff(yf)))))
        self.total_length = self.s[-1]
        self.cx = CubicSpline(self.s, xf, bc_type='natural')
        self.cy = CubicSpline(self.s, yf, bc_type='natural')


class TrackingMPC:
    """Unicycle MPC over N steps of dt tracking (x, y, theta, v) references."""

    def __init__(self, N, dt, v_max, w_max, wheel_v_max, track, a_max, alpha_max, weights):
        self.N, self.dt = N, dt
        self.v_max, self.w_max = v_max, w_max
        self.u_prev = None
        opti = ca.Opti()
        V, W = opti.variable(N), opti.variable(N)
        x0, y0, th0 = opti.parameter(), opti.parameter(), opti.parameter()
        v_last, w_last = opti.parameter(), opti.parameter()
        xr, yr, thr, vr = (opti.parameter(N) for _ in range(4))

        q_pos, q_th, r_v, r_w, r_dv, r_dw = weights
        x, y, th = x0, y0, th0
        J = 0
        for i in range(N):
            x = x + V[i] * ca.cos(th) * dt
            y = y + V[i] * ca.sin(th) * dt
            th = th + W[i] * dt
            dth = ca.atan2(ca.sin(th - thr[i]), ca.cos(th - thr[i]))
            J += q_pos * ((x - xr[i]) ** 2 + (y - yr[i]) ** 2) + q_th * dth ** 2
            J += r_v * (V[i] - vr[i]) ** 2 + r_w * W[i] ** 2
            dv = V[i] - (V[i - 1] if i else v_last)
            dw = W[i] - (W[i - 1] if i else w_last)
            J += r_dv * dv ** 2 + r_dw * dw ** 2
            opti.subject_to(opti.bounded(-a_max * dt, dv, a_max * dt))
            opti.subject_to(opti.bounded(-alpha_max * dt, dw, alpha_max * dt))
            # each wheel's linear speed within its limit
            opti.subject_to(opti.bounded(-wheel_v_max, V[i] + W[i] * track / 2.0, wheel_v_max))
            opti.subject_to(opti.bounded(-wheel_v_max, V[i] - W[i] * track / 2.0, wheel_v_max))
        opti.subject_to(opti.bounded(0.0, V, v_max))
        opti.subject_to(opti.bounded(-w_max, W, w_max))
        opti.minimize(J)
        opti.solver('ipopt', {'expand': True, 'print_time': False},
                    {'max_iter': 50, 'print_level': 0, 'sb': 'yes', 'tol': 1e-4,
                     'acceptable_tol': 1e-2, 'warm_start_init_point': 'yes'})

        self.opti, self.V, self.W = opti, V, W
        self.p = dict(x0=x0, y0=y0, th0=th0, v_last=v_last, w_last=w_last, xr=xr, yr=yr, thr=thr, vr=vr)

    def solve(self, state, last_cmd, refs):
        o, p = self.opti, self.p
        for k, v in zip(('x0', 'y0', 'th0'), state):
            o.set_value(p[k], v)
        o.set_value(p['v_last'], last_cmd[0])
        o.set_value(p['w_last'], last_cmd[1])
        for k, col in zip(('xr', 'yr', 'thr', 'vr'), zip(*refs)):
            o.set_value(p[k], list(col))
        if self.u_prev is not None:
            o.set_initial(self.V, np.append(self.u_prev[1:, 0], self.u_prev[-1, 0]))
            o.set_initial(self.W, np.append(self.u_prev[1:, 1], self.u_prev[-1, 1]))
        else:
            o.set_initial(self.V, [r[3] for r in refs])
            o.set_initial(self.W, 0.0)
        try:
            sol = o.solve()
            v, w = sol.value(self.V), sol.value(self.W)
        except RuntimeError:
            v, w = o.debug.value(self.V), o.debug.value(self.W)
        self.u_prev = np.stack([np.atleast_1d(v), np.atleast_1d(w)], axis=1)
        return float(self.u_prev[0, 0]), float(self.u_prev[0, 1])


class MPCHardware(Node):

    def __init__(self):
        super().__init__('mpc_controller')
        d = self.declare_parameter
        d('rate', 10.0)
        d('horizon', 15)
        d('dt', 0.1)
        d('v_max', 0.12)          # m/s body speed cap
        d('w_max', 0.9)           # rad/s
        d('wheel_v_max', 0.21)    # m/s per wheel (60 rpm * 2*pi*0.0367 = 0.23, keep headroom)
        d('track_width', 0.239)
        d('a_max', 0.3)           # m/s^2
        d('alpha_max', 2.0)       # rad/s^2
        d('latency', 0.1)         # s, command-to-motion delay to predict over
        d('goal_tolerance', 0.03)
        d('goal_tolerance_end', 0.05)   # accepted once the path is used up (can't strafe sideways)
        d('yaw_tolerance', 0.06)
        d('rotate_in_place_err', 0.8)   # rad; larger heading error -> turn on the spot first
        d('approach_dist', 0.10)        # m; final approach aims straight at the goal point
        d('approach_speed', 0.06)       # m/s; creep speed for the final approach
        d('min_turn_rate', 0.35)        # rad/s, below this the wheels stall
        d('turn_lead', 0.35)            # s; initial guess of delay + motor lag (coast after a stop); learnt online
        d('turn_timeout', 8.0)          # s; cap on a single turning attempt
        d('turn_attempts', 3)           # corrections from standstill before accepting the heading
        d('pose_timeout', 1.0)          # s without /filtered_odom -> stop
        d('weights', [200.0, 5.0, 10.0, 1.0, 30.0, 5.0])  # q_pos q_th r_v r_w r_dv r_dw
        P = lambda n: self.get_parameter(n).value  # noqa: E731
        self.P = P

        self.dt = float(P('dt'))
        self.mpc = TrackingMPC(int(P('horizon')), self.dt, float(P('v_max')), float(P('w_max')),
                               float(P('wheel_v_max')), float(P('track_width')), float(P('a_max')),
                               float(P('alpha_max')), [float(w) for w in P('weights')])
        # The first IPOPT solve carries ~0.4 s of one-off setup; pay it now, not while driving
        # (the ESP32 stops the motors after 0.5 s without /cmd_vel1).
        self.mpc.solve((0.0, 0.0, 0.0), (0.0, 0.0),
                       [(0.01 * (i + 1), 0.0, 0.0, 0.1) for i in range(self.mpc.N)])
        self.mpc.u_prev = None

        self.ref = None
        self.goal_yaw = None
        self.s = 0.0
        self.mode = 'idle'
        self.odom = None            # latest (x, y, th) in odom frame
        self.map_T_odom = None
        self.last_loc_time = None
        self.last_cmd = (0.0, 0.0)
        self.w_meas = 0.0            # measured yaw rate from /odom1 (ESP32 wheel+gyro EKF)
        self.turn_dir = None         # committed direction of the current on-the-spot turn
        self.turn_state = None       # None | 'turning' | 'settling'
        self.turn_attempts = 0
        self.settle_t0 = None
        self.approach_best = None
        self.turn_t0 = None
        self.turn_lead = float(self.P('turn_lead'))
        self.coast_probe = None      # (odom heading at stop, yaw rate at stop, time) to learn turn_lead
        self.run = None              # statistics of the current goal, published on /nav_result

        self.create_subscription(Odometry, '/odom1', self.odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/filtered_odom', self.loc_cb, 10)
        self.create_subscription(Path, '/planned_path', self.path_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel1', 10)
        self.result_pub = self.create_publisher(String, '/nav_result', 10)   # one JSON per goal
        self.create_timer(1.0 / float(P('rate')), self.tick)
        self.get_logger().info('MPC ready, waiting for /planned_path')

    # ── Inputs ────────────────────────────────────────────────────────────────
    def odom_cb(self, msg):
        p = msg.pose.pose
        new = (p.position.x, p.position.y, quat_to_yaw(p.orientation))
        if self.run is not None and self.odom is not None:
            self.run['driven_m'] += math.hypot(new[0] - self.odom[0], new[1] - self.odom[1])
            self.run['turned_rad'] += abs(wrap(new[2] - self.odom[2]))
        self.odom = new
        self.w_meas = msg.twist.twist.angular.z
        if self.coast_probe is not None:
            th0, w0, t0 = self.coast_probe
            waited = (self.get_clock().now() - t0).nanoseconds * 1e-9
            if (abs(self.w_meas) < 0.03 and waited > 0.15) or waited > 1.5:
                # how long the robot effectively kept turning after the stop command
                lead = wrap(self.odom[2] - th0) / w0
                if 0.05 < lead < 1.0:
                    self.turn_lead = 0.6 * self.turn_lead + 0.4 * lead
                    self.get_logger().info(f'Coast after stop: {lead:.2f} s -> turn_lead {self.turn_lead:.2f} s')
                self.coast_probe = None

    def loc_cb(self, msg):
        if self.odom is None:
            return
        p = msg.pose.pose
        map_T_base = (p.position.x, p.position.y, quat_to_yaw(p.orientation))
        self.map_T_odom = compose(map_T_base, inverse(self.odom))
        self.last_loc_time = self.get_clock().now()

    def pose(self):
        if self.odom is None or self.map_T_odom is None:
            return None
        return compose(self.map_T_odom, self.odom)

    def path_cb(self, msg):
        pts = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses])
        if len(pts) < 2:
            return
        if self.run is not None:      # the previous goal never finished
            self.finish_run('preempted', 'new path received')
        self.ref = HwReferencePath(pts)
        q = msg.poses[-1].pose.orientation
        self.goal_yaw = quat_to_yaw(q) if (q.x, q.y, q.z, q.w) != (0.0, 0.0, 0.0, 0.0) else None
        self.goal_xy = (pts[-1, 0], pts[-1, 1])
        pose = self.pose()
        self.s = self.ref.find_closest_s(pose[0], pose[1], 0.0, self.ref.total_length, 200) if pose else 0.0
        self.mpc.u_prev = None
        self.turn_dir = None
        self.turn_state = None
        self.turn_attempts = 0
        self.approach_best = None
        self.run = {'t0': self.get_clock().now(), 'path_m': float(self.ref.total_length),
                    'start': list(pose) if pose else None, 'driven_m': 0.0, 'turned_rad': 0.0,
                    'solve_ms': [], 'xte': [], 'spot_turn_reversals': 0, 'last_w': 0.0, 'mode_s': {}}
        self.mode = 'track'
        self.get_logger().info(f'New path: {self.ref.total_length:.2f} m')

    # ── Output ────────────────────────────────────────────────────────────────
    def send(self, v, w):
        self.last_cmd = (v, w)
        if self.run is not None and v == 0.0 and abs(w) > 0.05:   # direction changes of on-the-spot turns
            if w * self.run['last_w'] < 0.0:
                self.run['spot_turn_reversals'] += 1
            self.run['last_w'] = w
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    def stop(self, why):
        self.send(0.0, 0.0)
        if self.mode != 'idle':
            self.get_logger().info(why)
        if self.run is not None:
            self.finish_run('reached' if why.startswith('Goal reached') else 'aborted', why)
        self.mode = 'idle'
        self.ref = None

    def finish_run(self, result, why):
        """Publish this goal's statistics (one JSON message on /nav_result) for nav_metrics_logger."""
        run, self.run = self.run, None
        pose = self.pose()
        elapsed = (self.get_clock().now() - run['t0']).nanoseconds * 1e-9
        solve = sorted(run['solve_ms'])
        xte = run['xte']
        out = {
            'result': result, 'reason': why, 'time_s': round(elapsed, 2),
            'goal': [round(float(v), 4) for v in self.goal_xy] + ([round(self.goal_yaw, 4)] if self.goal_yaw is not None else []),
            'start': [round(v, 4) for v in run['start']] if run['start'] else None,
            'final': [round(v, 4) for v in pose] if pose else None,
            'pos_err_m': round(math.hypot(pose[0] - self.goal_xy[0], pose[1] - self.goal_xy[1]), 4) if pose else None,
            'yaw_err_deg': (round(math.degrees(wrap(pose[2] - self.goal_yaw)), 2)
                            if pose and self.goal_yaw is not None else None),
            'path_m': round(run['path_m'], 3), 'driven_m': round(run['driven_m'], 3),
            'turned_deg': round(math.degrees(run['turned_rad']), 1),
            'xte_rms_m': round(math.sqrt(sum(e * e for e in xte) / len(xte)), 4) if xte else None,
            'xte_max_m': round(max(xte), 4) if xte else None,
            'solve_ms_median': round(solve[len(solve) // 2], 2) if solve else None,
            'solve_ms_p95': round(solve[int(0.95 * (len(solve) - 1))], 2) if solve else None,
            'solve_ms_max': round(solve[-1], 2) if solve else None,
            'mpc_solves': len(solve), 'spot_turn_reversals': run['spot_turn_reversals'],
            'mode_s': {k: round(v, 1) for k, v in run['mode_s'].items()},
            'turn_lead_s': round(self.turn_lead, 3),
        }
        self.result_pub.publish(String(data=json.dumps(out)))

    def turn_cmd(self, err):
        w_max = float(self.P('w_max'))
        w = max(-w_max, min(w_max, 1.5 * err))
        if abs(w) < float(self.P('min_turn_rate')):
            w = math.copysign(float(self.P('min_turn_rate')), err)
        return w

    def rotate(self, target, heading, tol):
        """One step of an on-the-spot turn. Returns (finished, w).

        Each attempt: turn in a committed direction (so a ~180 deg turn cannot dither when noise
        flips which way is shorter), stop as soon as coasting (measured rate * learnt turn_lead)
        will carry the robot onto the target, wait until it has actually stopped, then check.
        If still outside the tolerance, make another attempt from standstill, up to turn_attempts.
        Never reverses while moving, so it cannot shake.
        """
        now = self.get_clock().now()
        err = wrap(target - heading)

        if self.turn_state == 'settling':
            waited = (now - self.settle_t0).nanoseconds * 1e-9
            if (abs(self.w_meas) > 0.02 or waited < 0.3) and waited < 2.0:   # let it come to rest
                return False, 0.0
            self.turn_state = None
            if abs(err) < tol:
                self.turn_attempts = 0
                return True, 0.0
            if self.turn_attempts >= int(self.P('turn_attempts')):
                self.get_logger().warn(
                    f'Turn ended {math.degrees(err):+.1f} deg from target after {self.turn_attempts} attempts')
                self.turn_attempts = 0
                return True, 0.0

        if self.turn_state is None:                      # start an attempt
            self.turn_dir = 1.0 if err >= 0.0 else -1.0
            self.turn_t0 = now
            self.turn_state = 'turning'
            self.turn_attempts += 1

        if abs(err) > math.pi / 2 and err * self.turn_dir < 0.0:
            err += 2.0 * math.pi * self.turn_dir           # keep going the committed way round
        coast = err - self.w_meas * self.turn_lead
        elapsed = (now - self.turn_t0).nanoseconds * 1e-9
        if abs(err) < tol or coast * self.turn_dir <= 0.0 or elapsed > float(self.P('turn_timeout')):
            self.turn_state = 'settling'
            self.settle_t0 = now
            if abs(self.w_meas) > 0.15 and self.odom is not None:
                self.coast_probe = (self.odom[2], self.w_meas, now)
            return False, 0.0
        return False, self.turn_cmd(err)

    def reference(self, s0, v_cap):
        """N reference points marching along the path at a curvature- and goal-limited speed."""
        wheel = float(self.P('wheel_v_max'))
        half_L = float(self.P('track_width')) / 2.0
        refs, s = [], s0
        for _ in range(self.mpc.N):
            k = self.ref.curvature(s)
            v = min(v_cap, wheel / (1.0 + k * half_L))
            v = min(v, max(0.0, (self.ref.total_length - s) / 0.4) * v_cap)   # ease in over 40 cm
            s = min(s + v * self.dt, self.ref.total_length)
            x, y = self.ref.eval(s)
            refs.append((x, y, self.ref.heading(s), v))
        return refs

    # ── Control loop ──────────────────────────────────────────────────────────
    def set_mode(self, mode):
        if mode != self.mode:
            self.turn_state = None          # every on-the-spot turn starts fresh in a new mode
            self.turn_attempts = 0
            self.approach_best = None
        self.mode = mode

    def finish_position(self):
        self.set_mode('align' if self.goal_yaw is not None else 'done')

    def tick(self):
        if self.mode == 'idle':
            return
        if (self.last_loc_time is None or
                (self.get_clock().now() - self.last_loc_time).nanoseconds * 1e-9 > float(self.P('pose_timeout'))):
            self.stop('Stopping: no localization pose (is ekfloc_hardware running?)')
            return

        pose = self.pose()
        if self.run is not None:
            ms = self.run['mode_s']
            ms[self.mode] = ms.get(self.mode, 0.0) + 1.0 / float(self.P('rate'))
        # Predict where the robot will be when this command takes effect
        lat = float(self.P('latency'))
        v0, w0 = self.last_cmd
        x = pose[0] + v0 * lat * math.cos(pose[2] + 0.5 * w0 * lat)
        y = pose[1] + v0 * lat * math.sin(pose[2] + 0.5 * w0 * lat)
        th = wrap(pose[2] + w0 * lat)

        dist_goal = math.hypot(self.goal_xy[0] - pose[0], self.goal_xy[1] - pose[1])
        if self.mode in ('track', 'turn') and dist_goal < float(self.P('approach_dist')):
            self.set_mode('approach')

        if self.mode == 'approach':
            self.approach_step(pose, dist_goal)
            if self.mode == 'approach':
                return

        if self.mode == 'align':
            finished, w = self.rotate(self.goal_yaw, pose[2], float(self.P('yaw_tolerance')))
            if not finished:
                self.send(0.0, w)
                return
            self.set_mode('done')
        if self.mode == 'done':
            self.stop(f'Goal reached: ({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):.0f} deg), '
                      f'{dist_goal * 100:.1f} cm from goal')
            return

        self.s = self.ref.find_closest_s(x, y, self.s, window=0.3)
        path_yaw = self.ref.heading(min(self.s + 0.05, self.ref.total_length))
        if abs(wrap(path_yaw - th)) > float(self.P('rotate_in_place_err')) or self.mode == 'turn':
            # Face the path first; resume tracking once roughly aligned
            self.set_mode('turn')
            finished, w = self.rotate(path_yaw, pose[2], 0.25)
            if not finished:
                self.mpc.u_prev = None
                self.send(0.0, w)
                return
            self.set_mode('track')

        t_solve = time.perf_counter()
        v, w = self.mpc.solve((x, y, th), self.last_cmd, self.reference(self.s, float(self.P('v_max'))))
        if self.run is not None:
            self.run['solve_ms'].append((time.perf_counter() - t_solve) * 1000.0)
            rx, ry = self.ref.eval(self.ref.find_closest_s(pose[0], pose[1], self.s, window=0.3))
            self.run['xte'].append(math.hypot(pose[0] - rx, pose[1] - ry))
        self.send(v, w)
        self.get_logger().info(
            f'v={v:.3f} w={w:+.2f} | {self.s:.2f}/{self.ref.total_length:.2f} m, goal {dist_goal * 100:.0f} cm',
            throttle_duration_sec=1.0)

    def approach_step(self, pose, dist):
        """Last few cm: aim at the goal point itself (not the path tangent, which can swing
        around at the very end of a smoothed path) and creep in slowly and steadily."""
        tol = float(self.P('goal_tolerance'))
        tol_end = float(self.P('goal_tolerance_end'))
        bearing = wrap(math.atan2(self.goal_xy[1] - pose[1], self.goal_xy[0] - pose[0]) - pose[2])
        passed = self.approach_best is not None and dist > self.approach_best + 0.01
        if dist < tol or (dist < tol_end and (abs(bearing) > math.pi / 2 or passed)):
            self.finish_position()          # close enough; the forward-only robot can't strafe
            self.send(0.0, 0.0)
            return
        self.approach_best = dist if self.approach_best is None else min(self.approach_best, dist)

        if self.turn_state is not None or (abs(bearing) > 0.6 and dist > tol_end):
            finished, w = self.rotate(wrap(pose[2] + bearing), pose[2], 0.2)
            if not finished:
                self.send(0.0, w)
                return
        # A few cm out, 1 cm of localization noise swings the bearing by ~20 deg: fade the
        # steering out over the last 5 cm and just creep straight, or the robot wiggles.
        fade = min(1.0, max(0.0, (dist - tol_end) / 0.05))
        v = min(float(self.P('approach_speed')), max(0.03, 0.8 * dist))
        w = max(-0.4, min(0.4, 1.5 * bearing)) * fade
        self.send(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = MPCHardware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
