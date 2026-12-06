"""EKF localization on hardware against a fixed cylinder map.

Reuses the hardware EKF-SLAM node (same odometry motion model, same cylinder detector,
same TF/topic outputs), but the filter state is only the robot pose [x, y, theta].
Landmarks come from a map file (or the measured arena positions) and are never moved;
their map uncertainty is folded into the innovation covariance instead.
"""
import math as m

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped

from ekfslam.ekfnode_hardware import ekfnode, euler_from_quaternion, norm_angle


class ekflocnode(ekfnode):

    def __init__(self):
        super().__init__()

        # '' -> use the measured landmark positions ('ground_truth_landmarks' + 'landmark_radius')
        self.declare_parameter('map_file', '')
        self.declare_parameter('map_min_std', 0.01)   # m, floor on each landmark's position std
        # Recovery when visible cylinders stop matching the map
        self.declare_parameter('lost_ticks_before_inflate', 3)
        self.declare_parameter('max_inflate_std_xy', 0.30)      # m
        self.declare_parameter('max_inflate_std_theta', 0.35)   # rad (~20 deg)
        self.lost_ticks = 0

        self.map_lm, self.map_cov = self.load_map(self.p('map_file'))

        # RViz "2D Pose Estimate"
        self.initialpose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.initialpose_callback, 10)

    # ── Map ───────────────────────────────────────────────────────────────────
    def load_map(self, path):
        floor = float(self.p('map_min_std')) ** 2
        lms, covs = [], []
        if path:
            with open(path) as f:
                data = yaml.safe_load(f)
            for lm in data.get('landmarks', []):
                pos, var = lm['position'], lm.get('variance', {})
                lms.append([float(pos['x']), float(pos['y']), float(pos['r'])])
                covs.append(np.diag([max(float(var.get('x', 0.0)), floor),
                                     max(float(var.get('y', 0.0)), floor),
                                     max(float(var.get('r', 0.0)), 1e-6)]))
            source = path
        else:
            flat = list(self.p('ground_truth_landmarks'))
            r = float(self.p('landmark_radius'))
            for i in range(0, len(flat) - 1, 2):
                lms.append([float(flat[i]), float(flat[i + 1]), r])
                covs.append(np.diag([floor, floor, 1e-6]))
            source = 'measured positions (ground_truth_landmarks)'

        if not lms:
            raise RuntimeError(f'No landmarks in map: {source}')
        self.get_logger().info(f'Localizing against {len(lms)} landmarks from {source}: ' +
                               ', '.join(f'({x:.3f}, {y:.3f})' for x, y, _ in lms))
        return np.array(lms), covs

    # ── Initial pose from RViz ────────────────────────────────────────────────
    def initialpose_callback(self, msg: PoseWithCovarianceStamped):
        if self.state_matrix is None:
            self.get_logger().warn('No odometry yet; ignoring /initialpose')
            return
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.state_matrix[:, 0] = [msg.pose.pose.position.x, msg.pose.pose.position.y, norm_angle(yaw)]

        c = msg.pose.covariance
        P = np.array([[c[0], c[1], c[5]],
                      [c[6], c[7], c[11]],
                      [c[30], c[31], c[35]]])
        # RViz sends a fixed 0.25 m / ~15 deg; fall back to the configured start uncertainty if absent.
        self.covar_matrix = P if np.all(np.diag(P) > 0) else self.initial_pose_covariance()
        self.pred_x, self.pred_y, self.pred_theta = self.odom_x, self.odom_y, self.odom_theta
        self.get_logger().info(
            f'Pose reset from /initialpose: ({self.state_matrix[0, 0]:.3f}, '
            f'{self.state_matrix[1, 0]:.3f}, {m.degrees(self.state_matrix[2, 0]):.1f} deg)')

    # ── Measurement model against a fixed landmark ────────────────────────────
    def innovation(self, obs_idx, lm_idx):
        """Return (y, H_r, S) for observation obs_idx against map landmark lm_idx."""
        rx, ry, rth = self.state_matrix[0:3, 0]
        lx, ly, lr = self.map_lm[lm_idx]
        dx, dy = lx - rx, ly - ry
        q = dx * dx + dy * dy
        if q < 1e-5:
            return None
        sq = m.sqrt(q)

        h = np.array([[sq], [norm_angle(m.atan2(dy, dx) - rth)], [lr]])
        y = self.zm[:, obs_idx].reshape(3, 1) - h
        y[1, 0] = norm_angle(y[1, 0])

        H_r = np.array([[-dx / sq, -dy / sq, 0.0],
                        [dy / q, -dx / q, -1.0],
                        [0.0, 0.0, 0.0]])
        H_l = np.array([[dx / sq, dy / sq, 0.0],
                        [-dy / q, dx / q, 0.0],
                        [0.0, 0.0, 1.0]])
        R_tot = H_l @ self.map_cov[lm_idx] @ H_l.T + self.sensor_noise()
        S = H_r @ self.covar_matrix @ H_r.T + R_tot
        return y, H_r, S, R_tot

    # ── Data association: Mahalanobis nearest neighbour, one-to-one ───────────
    def state_match(self):
        self.matched_landmarks = []
        gate = float(self.p('mahalanobis_threshold'))
        pairs = []
        for i in range(self.zm.shape[1]):
            for j in range(len(self.map_lm)):
                res = self.innovation(i, j)
                if res is None:
                    continue
                y, _, S, _ = res
                d2 = float((y.T @ np.linalg.solve(S, y))[0, 0])
                if d2 < gate:
                    pairs.append((d2, i, j))
        pairs.sort()
        used_o, used_l = set(), set()
        for _, i, j in pairs:
            if i not in used_o and j not in used_l:
                self.matched_landmarks.append((i, j))
                used_o.add(i)
                used_l.add(j)

        unmatched = self.zm.shape[1] - len(self.matched_landmarks)
        if self.zm.shape[1] and not self.matched_landmarks:
            # Cylinders visible but nothing fits: the pose is probably off by more than its
            # covariance admits (e.g. robot placed a bit off the start mark). Widen the pose
            # covariance step by step, up to a cap, so the gate can let the map back in.
            self.lost_ticks += 1
            if self.lost_ticks >= int(self.p('lost_ticks_before_inflate')):
                cap_xy = float(self.p('max_inflate_std_xy')) ** 2
                cap_th = float(self.p('max_inflate_std_theta')) ** 2
                P = self.covar_matrix
                if P[0, 0] < cap_xy or P[1, 1] < cap_xy or P[2, 2] < cap_th:
                    P *= 1.5
                    P[0, 0] = min(P[0, 0], cap_xy)
                    P[1, 1] = min(P[1, 1], cap_xy)
                    P[2, 2] = min(P[2, 2], cap_th)
                    # keep it a valid covariance after clipping the diagonal
                    d = np.sqrt(np.diag(P))
                    corr = np.clip(P / np.outer(d, d), -0.99, 0.99)
                    np.fill_diagonal(corr, 1.0)
                    self.covar_matrix = corr * np.outer(d, d)
            self.get_logger().warn(
                f'{self.zm.shape[1]} cylinder(s) seen but none match the map '
                f'(pose std now {100 * m.sqrt(self.covar_matrix[0, 0]):.0f} cm, '
                f'{m.degrees(m.sqrt(self.covar_matrix[2, 2])):.0f} deg): check the start pose or the map',
                throttle_duration_sec=2.0)
            return
        self.lost_ticks = 0
        if unmatched:
            self.get_logger().info(f'{unmatched} detection(s) not in the map (ignored)',
                                   throttle_duration_sec=2.0)

    # ── Correction: robot pose only ───────────────────────────────────────────
    def correction_step(self):
        for obs_idx, lm_idx in self.matched_landmarks:
            res = self.innovation(obs_idx, lm_idx)   # recompute with the latest pose
            if res is None:
                continue
            y, H, S, R_tot = res
            K = self.covar_matrix @ H.T @ np.linalg.inv(S)
            self.state_matrix = self.state_matrix + K @ y
            self.state_matrix[2, 0] = norm_angle(self.state_matrix[2, 0])
            I_KH = np.eye(3) - K @ H
            self.covar_matrix = I_KH @ self.covar_matrix @ I_KH.T + K @ R_tot @ K.T

    # ── Outputs: same topics as SLAM; /slam_state carries the fixed map for RViz ──
    def publish_outputs(self):
        robot = self.state_matrix
        self.state_matrix = np.vstack([robot, self.map_lm.reshape(-1, 1)])
        try:
            super().publish_outputs()
        finally:
            self.state_matrix = robot


def main(args=None):
    rclpy.init(args=args)
    node = ekflocnode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()   # localization never writes maps
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
