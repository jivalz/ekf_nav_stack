import os
import traceback
import math as m

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def euler_from_quaternion(quaternion):
    x, y, z, w = quaternion
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = m.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = m.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = m.atan2(t3, t4)
    return roll, pitch, yaw


def quaternion_from_euler(roll, pitch, yaw):
    qx = m.sin(roll/2) * m.cos(pitch/2) * m.cos(yaw/2) - m.cos(roll/2) * m.sin(pitch/2) * m.sin(yaw/2)
    qy = m.cos(roll/2) * m.sin(pitch/2) * m.cos(yaw/2) + m.sin(roll/2) * m.cos(pitch/2) * m.sin(yaw/2)
    qz = m.cos(roll/2) * m.cos(pitch/2) * m.sin(yaw/2) - m.sin(roll/2) * m.sin(pitch/2) * m.cos(yaw/2)
    qw = m.cos(roll/2) * m.cos(pitch/2) * m.cos(yaw/2) + m.sin(roll/2) * m.sin(pitch/2) * m.sin(yaw/2)
    return [qx, qy, qz, qw]


def norm_angle(angle):
    return m.atan2(m.sin(angle), m.cos(angle))


class ekfnode(Node):
    """EKF-SLAM on hardware: /odom1 (ESP32 wheel+gyro odometry) + /scan1 (LD19) -> map of cylinders.

    State: [x, y, theta, l1x, l1y, l1r, l2x, l2y, l2r, ...] in the map frame.
    The map frame is the arena frame: the robot starts at (initial_x, initial_y, initial_theta).
    """

    def __init__(self):
        super().__init__('ekfnode')

        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE
        )
        self.odom_sub = self.create_subscription(Odometry, '/odom1', self.odom_callback, odom_qos)
        self.scan_sub = self.create_subscription(LaserScan, '/scan1', self.scan_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/filtered_odom', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.state_pub = self.create_publisher(Float32MultiArray, '/slam_state', 10)
        self.scan_map_pub = self.create_publisher(LaserScan, '/scan_map', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        # ── LiDAR mounting (relative to wheel-axle centre / base_link) ─────────
        self.declare_parameter('lidar_frame', 'lidar_link')
        self.declare_parameter('lidar_x', 0.0)
        self.declare_parameter('lidar_y', 0.0)
        self.declare_parameter('lidar_z', 0.21)
        self.declare_parameter('lidar_yaw', 0.0)

        # ── Start pose in the arena/map frame (origin = centre cylinder) ──────
        # Robot starts 39 cm from the left and bottom walls of the 185 x 200 cm
        # arena, facing the top wall.
        self.declare_parameter('initial_x', -0.535)
        self.declare_parameter('initial_y', -0.61)
        self.declare_parameter('initial_theta', m.pi / 2.0)
        self.declare_parameter('initial_std_xy', 0.02)       # m
        self.declare_parameter('initial_std_theta', 0.035)   # rad (~2 deg)

        # ── Cylinder detection ────────────────────────────────────────────────
        self.declare_parameter('cylinder_min_radius', 0.07)
        self.declare_parameter('cylinder_max_radius', 0.13)
        self.declare_parameter('landmark_radius', 0.10)       # known radius; <= 0 to estimate centre from free fit
        self.declare_parameter('circle_fit_max_rms', 0.012)   # m, residual of points to fitted circle
        self.declare_parameter('jump_threshold', 0.15)        # m, range jump that separates objects
        self.declare_parameter('max_dropout_gap', 2)          # beams; bridge missing returns up to this long
        self.declare_parameter('min_cluster_points', 5)
        self.declare_parameter('max_cluster_points', 80)
        self.declare_parameter('min_valid_range', 0.15)  # level LiDAR at 0.21 m sees no floor
        self.declare_parameter('max_detection_range', 3.0)

        # ── EKF noise & data association ──────────────────────────────────────
        self.declare_parameter('meas_noise_range', 0.02)
        self.declare_parameter('meas_noise_bearing', 0.01)
        self.declare_parameter('meas_noise_radius', 0.02)
        self.declare_parameter('mahalanobis_threshold', 11.34)   # chi2, 3 dof, 99 %
        self.declare_parameter('assoc_max_range_diff', 0.4)
        self.declare_parameter('assoc_max_bearing_deg', 20.0)
        # Odometry motion-model noise (Thrun's alpha1..alpha4)
        self.declare_parameter('alpha_rot_rot', 0.05)     # rad^2 per rad^2 of rotation
        self.declare_parameter('alpha_rot_trans', 0.02)   # rad^2 per m^2 of translation
        self.declare_parameter('alpha_trans_trans', 0.02) # m^2 per m^2 of translation
        self.declare_parameter('alpha_trans_rot', 0.005)  # m^2 per rad^2 of rotation

        # ── New-landmark validation (map-frame candidates) ────────────────────
        self.declare_parameter('min_detection_count', 3)     # sightings before a candidate becomes a landmark
        self.declare_parameter('candidate_match_dist', 0.15) # m
        self.declare_parameter('candidate_max_misses', 5)    # ticks without a sighting before dropping
        self.declare_parameter('min_landmark_separation', 0.35)  # m, never add a landmark this close to another

        # ── Map saving / ground truth ─────────────────────────────────────────
        self.declare_parameter('save_map_dir', '/home/jival/ekf_nav_stack/src/saved_maps')
        # Flat list [x1, y1, x2, y2, ...] in the arena frame; used only for the error report on save.
        self.declare_parameter('ground_truth_landmarks', [0.0, 0.0, -0.425, 0.50])

        self.save_pose_srv = self.create_service(Trigger, '/save_initial_pose', self.save_initial_pose_callback)
        self.load_pose_srv = self.create_service(Trigger, '/load_initial_pose', self.load_initial_pose_callback)
        self.initial_pose_file = os.path.join(self.get_parameter('save_map_dir').value, 'initial_pose.yaml')

        self.broadcast_static_lidar_tf()

        self.timer = self.create_timer(0.20, self.timer_callback)

        # Odometry motion deltas for this tick
        self.Dt = 0.0
        self.Dr1 = 0.0
        self.Dr2 = 0.0

        # Latest raw odom pose (odom frame) and snapshot at the last predict
        self.odom_x = None
        self.odom_y = None
        self.odom_theta = None
        self.pred_x = None
        self.pred_y = None
        self.pred_theta = None

        # EKF
        self.state_matrix = None
        self.covar_matrix = None
        self.dimension = 3
        self.R = None
        self.Gt_matrix = None

        # LiDAR
        self.ranges = None
        self.angle_min = 0.0
        self.angle_max = 0.0
        self.angle_increment = 0.0
        self.range_min = 0.0
        self.range_max = 10.0
        self.zm = np.zeros((3, 0))

        self.matched_landmarks = []
        self.candidates = []   # [{'x','y','count','misses','seen'}]

    # ──────────────────────────────────────────────────────────────────────────
    def p(self, name):
        return self.get_parameter(name).value

    def sensor_noise(self):
        return np.diag([float(self.p('meas_noise_range')) ** 2,
                        float(self.p('meas_noise_bearing')) ** 2,
                        float(self.p('meas_noise_radius')) ** 2])

    def broadcast_static_lidar_tf(self):
        static_t = TransformStamped()
        static_t.header.stamp = self.get_clock().now().to_msg()
        static_t.header.frame_id = 'base_link'
        static_t.child_frame_id = self.p('lidar_frame')
        static_t.transform.translation.x = float(self.p('lidar_x'))
        static_t.transform.translation.y = float(self.p('lidar_y'))
        static_t.transform.translation.z = float(self.p('lidar_z'))
        q = quaternion_from_euler(0, 0, float(self.p('lidar_yaw')))
        static_t.transform.rotation.x = q[0]
        static_t.transform.rotation.y = q[1]
        static_t.transform.rotation.z = q[2]
        static_t.transform.rotation.w = q[3]
        self.static_tf_broadcaster.sendTransform(static_t)

    def initial_pose_covariance(self):
        sxy = float(self.p('initial_std_xy'))
        sth = float(self.p('initial_std_theta'))
        return np.diag([sxy ** 2, sxy ** 2, sth ** 2])

    # ── Callbacks ─────────────────────────────────────────────────────────────
    def odom_callback(self, msg: Odometry):
        ort = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([ort.x, ort.y, ort.z, ort.w])
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_theta = norm_angle(yaw)

        # odom -> base_link. The ESP32 stamps with its own boot clock, so restamp with PC time
        # to keep it on the same clock as /scan1 and map -> odom.
        t_odom = TransformStamped()
        t_odom.header.stamp = self.get_clock().now().to_msg()
        t_odom.header.frame_id = 'odom'
        t_odom.child_frame_id = 'base_link'
        t_odom.transform.translation.x = self.odom_x
        t_odom.transform.translation.y = self.odom_y
        t_odom.transform.rotation = ort
        self.tf_broadcaster.sendTransform(t_odom)

        if self.state_matrix is None:
            # Motion deltas are frame independent, so the EKF can start at the known arena pose
            # while odometry starts at (0, 0, 0).
            self.pred_x, self.pred_y, self.pred_theta = self.odom_x, self.odom_y, self.odom_theta
            self.state_matrix = np.array([[float(self.p('initial_x'))],
                                          [float(self.p('initial_y'))],
                                          [norm_angle(float(self.p('initial_theta')))]])
            self.covar_matrix = self.initial_pose_covariance()
            self.dimension = 3
            self.get_logger().info(
                f'EKF initialised at arena pose x={self.state_matrix[0, 0]:.3f}, '
                f'y={self.state_matrix[1, 0]:.3f}, theta={self.state_matrix[2, 0]:.3f}')

    def scan_callback(self, msg: LaserScan):
        self.angle_min = msg.angle_min
        self.angle_max = msg.angle_max
        self.angle_increment = msg.angle_increment
        self.range_min = msg.range_min
        self.range_max = msg.range_max
        self.ranges = np.asarray(msg.ranges, dtype=float)

    # ── Prediction ────────────────────────────────────────────────────────────
    def compute_motion(self):
        if self.odom_x is None or self.pred_x is None:
            self.Dt = self.Dr1 = self.Dr2 = 0.0
            return

        dx = self.odom_x - self.pred_x
        dy = self.odom_y - self.pred_y
        self.Dt = m.hypot(dx, dy)

        if self.Dt > 0.001:
            self.Dr1 = norm_angle(m.atan2(dy, dx) - self.pred_theta)
            if abs(self.Dr1) > m.pi / 2.0:
                # Driving backwards: model it as a negative translation instead of a 180 deg turn,
                # otherwise the rotation noise explodes.
                self.Dt = -self.Dt
                self.Dr1 = norm_angle(self.Dr1 + m.pi)
            self.Dr2 = norm_angle(self.odom_theta - self.pred_theta - self.Dr1)
        else:
            self.Dt = 0.0
            self.Dr1 = 0.0
            self.Dr2 = norm_angle(self.odom_theta - self.pred_theta)

        self.pred_x, self.pred_y, self.pred_theta = self.odom_x, self.odom_y, self.odom_theta

    def predict_state(self):
        theta = self.state_matrix[2, 0]
        self.state_matrix[0, 0] += self.Dt * m.cos(theta + self.Dr1)
        self.state_matrix[1, 0] += self.Dt * m.sin(theta + self.Dr1)
        self.state_matrix[2, 0] = norm_angle(theta + self.Dr1 + self.Dr2)

    def compute_Gt(self):
        # Must use the heading *before* predict_state; called with that value.
        self.dimension = self.state_matrix.shape[0]
        theta = self._theta_before
        Gtx = np.eye(3)
        Gtx[0, 2] = -self.Dt * m.sin(theta + self.Dr1)
        Gtx[1, 2] = self.Dt * m.cos(theta + self.Dr1)
        self.Gt_matrix = np.eye(self.dimension)
        self.Gt_matrix[0:3, 0:3] = Gtx

    def control_covar_matrix(self):
        theta = self._theta_before
        V = np.zeros((self.dimension, 3))   # columns: d/dDt, d/dDr1, d/dDr2
        V[0, 0] = m.cos(theta + self.Dr1)
        V[0, 1] = -self.Dt * m.sin(theta + self.Dr1)
        V[1, 0] = m.sin(theta + self.Dr1)
        V[1, 1] = self.Dt * m.cos(theta + self.Dr1)
        V[2, 1] = 1.0
        V[2, 2] = 1.0

        a1 = float(self.p('alpha_rot_rot'))
        a2 = float(self.p('alpha_rot_trans'))
        a3 = float(self.p('alpha_trans_trans'))
        a4 = float(self.p('alpha_trans_rot'))
        dt2, r12, r22 = self.Dt ** 2, self.Dr1 ** 2, self.Dr2 ** 2
        # Noise scales with the motion: a stationary robot gains no uncertainty.
        M = np.diag([a3 * dt2 + a4 * (r12 + r22),
                     a1 * r12 + a2 * dt2,
                     a1 * r22 + a2 * dt2])
        self.R = V @ M @ V.T

    def predict_covariance(self):
        self.covar_matrix = self.Gt_matrix @ self.covar_matrix @ self.Gt_matrix.T + self.R

    # ── Cylinder detection ────────────────────────────────────────────────────
    def landmark_detect(self):
        self.zm = np.zeros((3, 0))
        if self.ranges is None or self.ranges.size < 3 or self.angle_increment == 0.0:
            return

        r = self.ranges
        n = r.size
        inc = self.angle_increment
        angles = self.angle_min + np.arange(n) * inc

        jump = float(self.p('jump_threshold'))
        min_pts = int(self.p('min_cluster_points'))
        max_pts = int(self.p('max_cluster_points'))
        min_valid = float(self.p('min_valid_range'))
        max_det = float(self.p('max_detection_range'))
        min_r = float(self.p('cylinder_min_radius'))
        max_r = float(self.p('cylinder_max_radius'))
        max_rms = float(self.p('circle_fit_max_rms'))
        known_r = float(self.p('landmark_radius'))

        valid = np.isfinite(r) & (r > max(self.range_min, 0.02)) & (r < self.range_max)
        full_scan = abs(n * inc - 2.0 * m.pi) < 2.0 * abs(inc)

        # Bridge short dropouts (LD19 drops single beams) when both sides belong to the same
        # surface; otherwise a dropout splits a wall into a fake "isolated object".
        max_gap = int(self.p('max_dropout_gap'))
        if max_gap > 0 and valid.any() and not valid.all():
            r = r.copy()
            valid = valid.copy()
            i = 0
            while i < n:
                if valid[i]:
                    i += 1
                    continue
                j = i
                while j < n and not valid[j]:
                    j += 1
                a, b = i - 1, j          # valid beams on either side of the gap [i, j)
                if full_scan:
                    a %= n
                    b %= n
                gap = j - i
                if (0 <= a < n and 0 <= b < n and valid[a] and valid[b] and gap <= max_gap
                        and abs(r[a] - r[b]) < jump):
                    for g in range(gap):
                        r[i + g] = r[a] + (r[b] - r[a]) * (g + 1) / (gap + 1)
                        valid[i + g] = True
                i = j

        # brk[i]: object boundary between beam i and beam i+1 (wrapping around on a 360 deg scan,
        # so a cylinder straight ahead at the 0/2pi seam is not split in two).
        r_clean = np.where(valid, r, 0.0)
        brk = ~valid | ~np.roll(valid, -1) | (np.abs(np.roll(r_clean, -1) - r_clean) > jump)
        if not full_scan:
            brk[-1] = True
        if not brk.any():
            return

        start = (int(np.argmax(brk)) + 1) % n
        clusters, cur = [], []
        for k in range(n):
            i = (start + k) % n
            if valid[i]:
                cur.append(i)
            if brk[i] and cur:
                clusters.append(cur)
                cur = []
        if cur:
            clusters.append(cur)

        def is_background(edge_idx, nb_idx):
            if not full_scan and (nb_idx < 0 or nb_idx >= n):
                return False          # object cut off by the scan edge: can't tell
            nb_idx %= n
            if not valid[nb_idx]:
                return True           # no return next to it: open space behind
            return r[nb_idx] > r[edge_idx] + jump

        lx = float(self.p('lidar_x'))
        ly = float(self.p('lidar_y'))
        lyaw = float(self.p('lidar_yaw'))

        obs = []
        for c in clusters:
            if not (min_pts <= len(c) <= max_pts):
                continue
            idx = np.array(c)
            rr = r[idx]
            if not (min_valid < rr.min() < max_det):
                continue
            # A cylinder stands in front of what is behind it on both sides
            if not (is_background(c[0], c[0] - 1) and is_background(c[-1], c[-1] + 1)):
                continue

            px = rr * np.cos(angles[idx])
            py = rr * np.sin(angles[idx])

            # Algebraic (Kasa) circle fit: x^2 + y^2 = 2a x + 2b y + c
            A = np.column_stack([px, py, np.ones_like(px)])
            bvec = px ** 2 + py ** 2
            sol, *_ = np.linalg.lstsq(A, bvec, rcond=None)
            cx, cy = sol[0] / 2.0, sol[1] / 2.0
            rad_sq = sol[2] + cx ** 2 + cy ** 2
            if rad_sq <= 0.0:
                continue
            rad = m.sqrt(rad_sq)
            resid = np.hypot(px - cx, py - cy) - rad
            rms = float(np.sqrt(np.mean(resid ** 2)))

            # Walls fit huge circles, corners fit badly, and a convex object has its centre
            # behind its surface (a concave arena corner has it in front).
            if not (min_r < rad < max_r) or rms > max_rms or m.hypot(cx, cy) <= rr.mean() + 0.25 * rad:
                continue

            if known_r > 0.0:
                # Refine the centre with the radius fixed: much less noisy along the range axis.
                for _ in range(5):
                    dxs, dys = px - cx, py - cy
                    d = np.maximum(np.hypot(dxs, dys), 1e-6)
                    e = d - known_r
                    J = np.column_stack([-dxs / d, -dys / d])
                    step, *_ = np.linalg.lstsq(J, -e, rcond=None)
                    cx += step[0]
                    cy += step[1]
                    if abs(step[0]) + abs(step[1]) < 1e-5:
                        break

            # lidar frame -> base_link
            bx = cx * m.cos(lyaw) - cy * m.sin(lyaw) + lx
            by = cx * m.sin(lyaw) + cy * m.cos(lyaw) + ly
            obs.append((m.hypot(bx, by), norm_angle(m.atan2(by, bx)), rad))

        if obs:
            self.zm = np.array(obs).T
            self.get_logger().info(
                'Cylinders: ' + ', '.join(f'(r={o[0]:.2f} m, phi={m.degrees(o[1]):.0f} deg, R={o[2]:.3f})'
                                          for o in obs),
                throttle_duration_sec=1.0)

    # ── Data association & map growth ─────────────────────────────────────────
    def state_match(self):
        self.matched_landmarks = []
        n_obs = self.zm.shape[1]
        n_lm = (self.state_matrix.shape[0] - 3) // 3

        rb_x, rb_y, rb_th = self.state_matrix[0:3, 0]
        r_thr = float(self.p('assoc_max_range_diff'))
        phi_thr = m.radians(float(self.p('assoc_max_bearing_deg')))

        possible = []
        for i in range(n_obs):
            z_r, z_phi = self.zm[0, i], self.zm[1, i]
            for j in range(n_lm):
                k = 3 + 3 * j
                dx = self.state_matrix[k, 0] - rb_x
                dy = self.state_matrix[k + 1, 0] - rb_y
                pred_r = m.hypot(dx, dy)
                pred_phi = norm_angle(m.atan2(dy, dx) - rb_th)
                r_diff = abs(z_r - pred_r)
                phi_diff = abs(norm_angle(z_phi - pred_phi))
                if r_diff < r_thr and phi_diff < phi_thr:
                    possible.append((m.hypot(r_diff, pred_r * phi_diff), i, j))

        possible.sort(key=lambda t: t[0])
        used_obs, used_lm = set(), set()
        for _, i, j in possible:
            if i not in used_obs and j not in used_lm:
                self.matched_landmarks.append((i, j))
                used_obs.add(i)
                used_lm.add(j)

        unmatched = [i for i in range(n_obs) if i not in used_obs]
        self.update_candidates(unmatched)

    def update_candidates(self, unmatched_obs):
        """Track unmatched detections in the map frame; promote after N consistent sightings."""
        match_d = float(self.p('candidate_match_dist'))
        max_miss = int(self.p('candidate_max_misses'))
        min_count = int(self.p('min_detection_count'))
        min_sep = float(self.p('min_landmark_separation'))

        rb_x, rb_y, rb_th = self.state_matrix[0:3, 0]
        n_lm = (self.state_matrix.shape[0] - 3) // 3
        lms = [(self.state_matrix[3 + 3 * j, 0], self.state_matrix[4 + 3 * j, 0]) for j in range(n_lm)]

        for c in self.candidates:
            c['seen'] = False

        to_add = []
        for i in unmatched_obs:
            wx = rb_x + self.zm[0, i] * m.cos(rb_th + self.zm[1, i])
            wy = rb_y + self.zm[0, i] * m.sin(rb_th + self.zm[1, i])

            # Close to an existing landmark but not associated: a bad sighting, not a new cylinder.
            if any(m.hypot(wx - lx, wy - ly) < min_sep for lx, ly in lms):
                continue

            best, best_d = None, match_d
            for c in self.candidates:
                d = m.hypot(wx - c['x'], wy - c['y'])
                if d < best_d and not c['seen']:
                    best, best_d = c, d
            if best is None:
                best = {'x': wx, 'y': wy, 'count': 0, 'misses': 0, 'seen': False}
                self.candidates.append(best)
            best['count'] += 1
            best['x'] += (wx - best['x']) / best['count']
            best['y'] += (wy - best['y']) / best['count']
            best['misses'] = 0
            best['seen'] = True

            if best['count'] >= min_count:
                to_add.append(i)
                lms.append((wx, wy))
                best['count'] = -1   # mark for removal

        for c in self.candidates:
            if not c['seen']:
                c['misses'] += 1
        self.candidates = [c for c in self.candidates if c['count'] >= 0 and c['misses'] <= max_miss]

        for i in to_add:
            self.add_landmark(i)

    def add_landmark(self, obs_idx):
        """State augmentation with the full cross-covariance to the robot pose and the existing map."""
        x, y, th = self.state_matrix[0:3, 0]
        rng, phi, rad = self.zm[:, obs_idx]
        a = th + phi
        ca, sa = m.cos(a), m.sin(a)

        lm = np.array([[x + rng * ca], [y + rng * sa], [rad]])

        Gr = np.array([[1.0, 0.0, -rng * sa],
                       [0.0, 1.0, rng * ca],
                       [0.0, 0.0, 0.0]])
        Gz = np.array([[ca, -rng * sa, 0.0],
                       [sa, rng * ca, 0.0],
                       [0.0, 0.0, 1.0]])

        P = self.covar_matrix
        n = P.shape[0]
        P_lx = Gr @ P[0:3, :]                                   # 3 x n
        P_ll = Gr @ P[0:3, 0:3] @ Gr.T + Gz @ self.sensor_noise() @ Gz.T

        newP = np.zeros((n + 3, n + 3))
        newP[:n, :n] = P
        newP[n:, :n] = P_lx
        newP[:n, n:] = P_lx.T
        newP[n:, n:] = P_ll

        self.state_matrix = np.vstack([self.state_matrix, lm])
        self.covar_matrix = newP
        self.dimension = n + 3
        self.get_logger().info(
            f'New landmark #{(n - 3) // 3} at ({lm[0, 0]:.3f}, {lm[1, 0]:.3f}), r={rad:.3f}')

    # ── Correction ────────────────────────────────────────────────────────────
    def correction_step(self):
        if not self.matched_landmarks:
            return

        R_sensor = self.sensor_noise()
        mahal_thresh = float(self.p('mahalanobis_threshold'))

        for obs_idx, landmark_idx in self.matched_landmarks:
            robot_x, robot_y, robot_theta = self.state_matrix[0:3, 0]
            k = 3 + 3 * landmark_idx
            landmark_x, landmark_y, landmark_r = self.state_matrix[k:k + 3, 0]

            del_x = landmark_x - robot_x
            del_y = landmark_y - robot_y
            q = del_x ** 2 + del_y ** 2
            if q < 1e-5:
                continue
            sqrt_q = m.sqrt(q)

            h = np.array([[sqrt_q], [norm_angle(m.atan2(del_y, del_x) - robot_theta)], [landmark_r]])
            z = self.zm[:, obs_idx].reshape(3, 1)
            y = z - h
            y[1, 0] = norm_angle(y[1, 0])

            H = np.zeros((3, self.dimension))
            H[0, 0] = -del_x / sqrt_q
            H[0, 1] = -del_y / sqrt_q
            H[0, k] = del_x / sqrt_q
            H[0, k + 1] = del_y / sqrt_q
            H[1, 0] = del_y / q
            H[1, 1] = -del_x / q
            H[1, 2] = -1.0
            H[1, k] = -del_y / q
            H[1, k + 1] = del_x / q
            H[2, k + 2] = 1.0

            S = H @ self.covar_matrix @ H.T + R_sensor
            if np.linalg.cond(S) > 1e12:
                self.get_logger().warn('Near-singular innovation covariance, skipping update')
                continue

            mahal_sq = float((y.T @ np.linalg.solve(S, y))[0, 0])
            if mahal_sq > mahal_thresh:
                self.get_logger().info(
                    f'Landmark {landmark_idx}: rejected by gate ({mahal_sq:.1f} > {mahal_thresh})',
                    throttle_duration_sec=1.0)
                continue

            K = self.covar_matrix @ H.T @ np.linalg.inv(S)
            self.state_matrix = self.state_matrix + K @ y
            self.state_matrix[2, 0] = norm_angle(self.state_matrix[2, 0])

            I_KH = np.eye(self.dimension) - K @ H
            self.covar_matrix = I_KH @ self.covar_matrix @ I_KH.T + K @ R_sensor @ K.T

    # ── Main loop ─────────────────────────────────────────────────────────────
    def timer_callback(self):
        if self.state_matrix is None:
            return

        try:
            self.compute_motion()
            self._theta_before = self.state_matrix[2, 0]
            self.predict_state()
            self.compute_Gt()
            self.control_covar_matrix()
            self.predict_covariance()

            self.landmark_detect()
            self.state_match()
            self.correction_step()

            self.publish_outputs()
        except Exception as e:
            self.get_logger().error(f'Error in timer_callback: {e}\n{traceback.format_exc()}')

    def publish_outputs(self):
        stamp = self.get_clock().now().to_msg()
        x, y, th = self.state_matrix[0:3, 0]

        pmsg = PoseWithCovarianceStamped()
        pmsg.header.stamp = stamp
        pmsg.header.frame_id = 'map'
        pmsg.pose.pose.position.x = x
        pmsg.pose.pose.position.y = y
        q = quaternion_from_euler(0, 0, th)
        pmsg.pose.pose.orientation.x = q[0]
        pmsg.pose.pose.orientation.y = q[1]
        pmsg.pose.pose.orientation.z = q[2]
        pmsg.pose.pose.orientation.w = q[3]
        cov = np.zeros((6, 6))
        cov[0, 0] = self.covar_matrix[0, 0]
        cov[0, 1] = cov[1, 0] = self.covar_matrix[0, 1]
        cov[1, 1] = self.covar_matrix[1, 1]
        cov[0, 5] = cov[5, 0] = self.covar_matrix[0, 2]
        cov[1, 5] = cov[5, 1] = self.covar_matrix[1, 2]
        cov[5, 5] = self.covar_matrix[2, 2]
        pmsg.pose.covariance = cov.flatten().tolist()
        self.pub.publish(pmsg)

        omsg = Odometry()
        omsg.header = pmsg.header
        omsg.child_frame_id = 'base_link'
        omsg.pose = pmsg.pose
        self.odom_pub.publish(omsg)

        # map -> odom = T_map_base * inv(T_odom_base)
        if self.odom_x is not None:
            mo_th = norm_angle(th - self.odom_theta)
            mo_x = x - (self.odom_x * m.cos(mo_th) - self.odom_y * m.sin(mo_th))
            mo_y = y - (self.odom_x * m.sin(mo_th) + self.odom_y * m.cos(mo_th))
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'map'
            t.child_frame_id = 'odom'
            t.transform.translation.x = mo_x
            t.transform.translation.y = mo_y
            qm = quaternion_from_euler(0, 0, mo_th)
            t.transform.rotation.x = qm[0]
            t.transform.rotation.y = qm[1]
            t.transform.rotation.z = qm[2]
            t.transform.rotation.w = qm[3]
            self.tf_broadcaster.sendTransform(t)

        state_msg = Float32MultiArray()
        state_msg.data = self.state_matrix.flatten().tolist()
        self.state_pub.publish(state_msg)

        self.publish_scan_in_map_frame(stamp)

        self.get_logger().info(
            f'Pose ({x:.3f}, {y:.3f}, {m.degrees(th):.1f} deg)  '
            f'Landmarks: {(self.state_matrix.shape[0] - 3) // 3}  Candidates: {len(self.candidates)}',
            throttle_duration_sec=1.0)

    def publish_scan_in_map_frame(self, stamp):
        """Republish the latest scan for RViz (positioned via TF)."""
        if self.ranges is None:
            return
        scan_map = LaserScan()
        scan_map.header.stamp = stamp
        scan_map.header.frame_id = self.p('lidar_frame')
        scan_map.angle_min = self.angle_min
        scan_map.angle_max = self.angle_max
        scan_map.angle_increment = self.angle_increment
        scan_map.scan_time = 0.1
        scan_map.range_min = self.range_min
        scan_map.range_max = self.range_max
        scan_map.ranges = self.ranges.tolist()
        self.scan_map_pub.publish(scan_map)

    # ── Services ──────────────────────────────────────────────────────────────
    def save_initial_pose_callback(self, request, response):
        if self.state_matrix is None:
            response.success = False
            response.message = 'No EKF state available'
            return response
        try:
            with open(self.initial_pose_file, 'w') as f:
                f.write(f'x: {self.state_matrix[0, 0]:.6f}\n')
                f.write(f'y: {self.state_matrix[1, 0]:.6f}\n')
                f.write(f'theta: {self.state_matrix[2, 0]:.6f}\n')
            response.success = True
            response.message = (f'Saved pose: x={self.state_matrix[0, 0]:.3f}, '
                                f'y={self.state_matrix[1, 0]:.3f}, theta={self.state_matrix[2, 0]:.3f}')
        except Exception as e:
            response.success = False
            response.message = f'Failed: {e}'
        return response

    def load_initial_pose_callback(self, request, response):
        if self.state_matrix is None or not os.path.exists(self.initial_pose_file):
            response.success = False
            response.message = 'No EKF state yet or no saved pose file'
            return response
        try:
            vals = {}
            with open(self.initial_pose_file) as f:
                for line in f:
                    k, v = line.split(':')
                    vals[k.strip()] = float(v)
            # Reset only the robot pose in the map frame. Odometry keeps running in its own frame;
            # re-snapshot it so the next motion delta starts from here.
            self.state_matrix[0, 0] = vals['x']
            self.state_matrix[1, 0] = vals['y']
            self.state_matrix[2, 0] = norm_angle(vals['theta'])
            self.pred_x, self.pred_y, self.pred_theta = self.odom_x, self.odom_y, self.odom_theta
            self.covar_matrix[0:3, :] = 0.0
            self.covar_matrix[:, 0:3] = 0.0
            self.covar_matrix[0:3, 0:3] = self.initial_pose_covariance()
            response.success = True
            response.message = f"Loaded pose: x={vals['x']:.3f}, y={vals['y']:.3f}, theta={vals['theta']:.3f}"
        except Exception as e:
            response.success = False
            response.message = f'Failed: {e}'
        return response

    # ── Map saving ────────────────────────────────────────────────────────────
    def save_map(self):
        if self.state_matrix is None or self.state_matrix.shape[0] <= 3:
            self.get_logger().info('No landmarks to save.')
            return
        try:
            save_dir = self.p('save_map_dir')
            os.makedirs(save_dir, exist_ok=True)
            map_id = 1
            while os.path.exists(os.path.join(save_dir, f'saved_map_{map_id}.yaml')):
                map_id += 1
            filename = os.path.join(save_dir, f'saved_map_{map_id}.yaml')

            gt_flat = list(self.p('ground_truth_landmarks') or [])
            gt = [(gt_flat[i], gt_flat[i + 1]) for i in range(0, len(gt_flat) - 1, 2)]

            num_landmarks = (self.state_matrix.shape[0] - 3) // 3
            with open(filename, 'w') as f:
                f.write('frame: map (arena frame, origin = centre cylinder)\n')
                f.write('landmarks:\n')
                for i in range(num_landmarks):
                    k = 3 + 3 * i
                    x, y, r = self.state_matrix[k:k + 3, 0]
                    f.write(f'  - id: {i}\n')
                    f.write('    position:\n')
                    f.write(f'      x: {x:.4f}\n')
                    f.write(f'      y: {y:.4f}\n')
                    f.write(f'      r: {r:.4f}\n')
                    f.write('    variance:\n')
                    f.write(f'      x: {self.covar_matrix[k, k]:.6f}\n')
                    f.write(f'      y: {self.covar_matrix[k + 1, k + 1]:.6f}\n')
                    f.write(f'      r: {self.covar_matrix[k + 2, k + 2]:.6f}\n')
                    if gt:
                        j, d = min(((j, m.hypot(x - gx, y - gy)) for j, (gx, gy) in enumerate(gt)),
                                   key=lambda t: t[1])
                        f.write(f'    nearest_ground_truth: {j}\n')
                        f.write(f'    error_m: {d:.4f}\n')
                        self.get_logger().info(
                            f'Landmark {i}: ({x:.3f}, {y:.3f}) -> GT {j} {gt[j]}  error {d * 100:.1f} cm')
            self.get_logger().info(f'Saved {num_landmarks} landmarks to {filename}')
        except Exception as e:
            self.get_logger().error(f'Failed to save map: {e}')


def main(args=None):
    rclpy.init(args=args)
    ekf_node = ekfnode()
    try:
        rclpy.spin(ekf_node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        ekf_node.get_logger().error(f'Unexpected error: {e}')
    finally:
        ekf_node.save_map()
        ekf_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
