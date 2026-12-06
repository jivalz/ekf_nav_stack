"""Simulated arena shared by the evaluation scripts.

Same geometry as the real arena (185 x 200 cm, cylinders r = 10 cm at (0, 0) and (-0.425, 0.50),
robot starts at (-0.535, -0.61) facing +y). The nodes under test are imported straight from src/,
so results always reflect the current code; their ROS callbacks are driven directly with
synthetic messages (no ROS graph, no timing jitter, fully reproducible from the seed).
"""
import math as m
import os
import sys

import numpy as np

# Never talk to the robot: keep every simulated node on localhost and off the default domain.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ.setdefault('EVAL_ROS_DOMAIN_ID', '77')
os.environ['ROS_DOMAIN_ID'] = os.environ['EVAL_ROS_DOMAIN_ID']

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for pkg in ('ekfslam', 'global_planner'):
    sys.path.insert(0, os.path.join(SRC, pkg))

RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
FIGURES = os.path.join(RESULTS, 'figures')
os.makedirs(FIGURES, exist_ok=True)

# ── Arena (map frame, origin = centre cylinder) ──────────────────────────────
XMIN, XMAX, YMIN, YMAX = -0.925, 0.925, -1.0, 1.0
CYL = [(0.0, 0.0, 0.10), (-0.425, 0.50, 0.10)]
START = (-0.535, -0.61, m.pi / 2)
GAP_CENTRE = (-0.2125, 0.25)          # midpoint between the two cylinders (45.6 cm surface gap)

# ── Robot ────────────────────────────────────────────────────────────────────
HALF = 0.1485                          # 29.7 cm square
TRACK = 0.239
WHEEL_V_MAX = 0.23                     # 60 rpm, r = 3.67 cm

# ── LD19 model (from the lidar_noise calibration at 1 m) ─────────────────────
N_BEAMS = 503
RANGE_STD = 0.0035
DROPOUT = 0.02

# Drivetrain cases for the closed-loop tests: command delay, motor time constant, wheel stiction
DRIVETRAINS = {
    'responsive': dict(lat=0.10, tau=0.12, stick=0.00),
    'nominal':    dict(lat=0.15, tau=0.30, stick=0.02),
    'sluggish':   dict(lat=0.20, tau=0.45, stick=0.03),
}

# Survey drive used for SLAM / localization: one lap round the centre cylinder, a reverse and
# a 180 deg spin on the spot, then a second lap (loop closure). (v m/s, w rad/s, seconds)
_V, _W = 0.125, m.pi / 4
SURVEY = [(_V, 0, 2.4), (0, -_W, 2.0), (_V, 0, 8.0), (0, _W, 2.0), (_V, 0, 5.6), (0, _W, 2.0),
          (_V, 0, 5.6), (0, _W, 2.0), (_V, 0, 5.6),
          (-_V, 0, 2.4), (0, -_W, 4.0), (_V, 0, 2.4), (0, _W, 4.0),
          (_V, 0, 4.8), (0, _W, 2.0), (_V, 0, 5.6), (0, _W, 2.0), (_V, 0, 4.0)]


def wrap(a):
    return (a + m.pi) % (2 * m.pi) - m.pi


def cast(px, py, a):
    """Range from (px, py) along bearing a to the nearest wall or cylinder."""
    dx, dy = m.cos(a), m.sin(a)
    best = 12.0
    if dx:
        for t in ((XMIN - px) / dx, (XMAX - px) / dx):
            if t > 0 and YMIN <= py + t * dy <= YMAX:
                best = min(best, t)
    if dy:
        for t in ((YMIN - py) / dy, (YMAX - py) / dy):
            if t > 0 and XMIN <= px + t * dx <= XMAX:
                best = min(best, t)
    for cx, cy, r in CYL:
        fx, fy = px - cx, py - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - r * r)
        if disc >= 0:
            t = -b - m.sqrt(disc)
            if t > 0:
                best = min(best, t)
    return best


def scan_msg(rng, x, y, th):
    from sensor_msgs.msg import LaserScan
    s = LaserScan()
    inc = 2 * m.pi / N_BEAMS
    s.angle_min, s.angle_increment, s.angle_max = 0.0, inc, inc * (N_BEAMS - 1)
    s.range_min, s.range_max = 0.02, 12.0
    s.ranges = [cast(x, y, th + i * inc) + rng.normal(0, RANGE_STD) if rng.random() > DROPOUT
                else float('inf') for i in range(N_BEAMS)]
    return s


def quat(yaw):
    from geometry_msgs.msg import Quaternion
    return Quaternion(z=m.sin(yaw / 2), w=m.cos(yaw / 2))


def odom_msg(x, y, th, v=0.0, w=0.0):
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation = quat(th)
    msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
    return msg


def footprint_clearance(x, y, th):
    """Smallest gap (m) between the rotated 29.7 cm square and any wall/cylinder (< 0 = collision)."""
    c, s = m.cos(th), m.sin(th)
    corners = [(x + c * a - s * b, y + s * a + c * b) for a in (-HALF, HALF) for b in (-HALF, HALF)]
    d = min(min(px - XMIN, XMAX - px, py - YMIN, YMAX - py) for px, py in corners)
    for cx, cy, r in CYL:
        lx, ly = c * (cx - x) + s * (cy - y), -s * (cx - x) + c * (cy - y)
        qx, qy = max(-HALF, min(HALF, lx)), max(-HALF, min(HALF, ly))
        d = min(d, m.hypot(lx - qx, ly - qy) - r)
    return d


def draw_arena(ax, robot_at=None):
    import matplotlib.patches as mp
    ax.add_patch(mp.Rectangle((XMIN, YMIN), XMAX - XMIN, YMAX - YMIN, fill=False, lw=2, ec='#444'))
    for i, (cx, cy, r) in enumerate(CYL):
        ax.add_patch(mp.Circle((cx, cy), r, fc='#bbb', ec='#444', lw=1, zorder=1))
        ax.text(cx, cy, f'obs-{i + 1}', ha='center', va='center', fontsize=7, zorder=2)
    if robot_at is not None:
        x, y, th = robot_at
        ax.add_patch(mp.Rectangle((x - HALF, y - HALF), 2 * HALF, 2 * HALF, angle=m.degrees(th),
                                  rotation_point='center', fill=False, ec='#2a7', lw=1, ls='--'))
    ax.set_aspect('equal')
    ax.set_xlim(XMIN - 0.05, XMAX + 0.05)
    ax.set_ylim(YMIN - 0.05, YMAX + 0.05)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')


def cov_ellipse(ax, x, y, P, n_sigma=3.0, **kw):
    import matplotlib.patches as mp
    vals, vecs = np.linalg.eigh(np.asarray(P)[:2, :2])
    vals = np.maximum(vals, 1e-12)
    ang = m.degrees(m.atan2(vecs[1, 1], vecs[0, 1]))
    ax.add_patch(mp.Ellipse((x, y), 2 * n_sigma * m.sqrt(vals[1]), 2 * n_sigma * m.sqrt(vals[0]),
                            angle=ang, fill=False, **kw))


def md_table(header, rows):
    out = ['| ' + ' | '.join(header) + ' |', '|' + '|'.join('---' for _ in header) + '|']
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out)
