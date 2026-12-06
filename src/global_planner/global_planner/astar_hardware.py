#!/usr/bin/env python3
"""A* global planner for the hardware arena.

Costmap = arena walls + cylinders (from the same map source as localization), inflated by the
robot radius, plus a soft cost band so paths keep clear of obstacles instead of grazing them.
The raw grid path is shortened by line-of-sight checks and resampled before publishing.
"""
import heapq
import math

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker

LETHAL = 100


class AStarHardware(Node):

    def __init__(self):
        super().__init__('astar_planner')

        # Arena in the map frame (origin = centre cylinder): 185 x 200 cm
        self.declare_parameter('arena_min_x', -0.925)
        self.declare_parameter('arena_max_x', 0.925)
        self.declare_parameter('arena_min_y', -1.0)
        self.declare_parameter('arena_max_y', 1.0)
        self.declare_parameter('resolution', 0.02)
        # Square robot, 29.7 x 29.7 cm, base_link (LiDAR) at its centre.
        #  - cylinders are inflated by the half-width: driving past/through the 45.6 cm gap
        #    only needs the robot's width;
        #  - walls, and any spot where the robot turns on the spot (the goal), need the corner
        #    radius, which is what a rotation sweeps.
        self.declare_parameter('robot_half_width', 0.1485)
        self.declare_parameter('robot_corner_radius', 0.21)
        self.declare_parameter('safety_margin', 0.02)
        # The robot may turn on the spot anywhere within the final approach (10 cm) of the goal,
        # so a goal needs this much extra room for the corners.
        self.declare_parameter('goal_turn_slack', 0.10)   # = MPC approach_dist: it may turn that far out
        self.declare_parameter('soft_band', 0.08)       # m beyond inflation with extra cost
        self.declare_parameter('soft_weight', 2.0)      # cost multiplier at the inner edge of the band
        self.declare_parameter('waypoint_spacing', 0.05)
        # Same map source as localization: '' -> measured positions
        self.declare_parameter('map_file', '')
        self.declare_parameter('ground_truth_landmarks', [0.0, 0.0, -0.425, 0.50])
        self.declare_parameter('landmark_radius', 0.10)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.res = float(p('resolution'))
        self.ox, self.oy = float(p('arena_min_x')), float(p('arena_min_y'))
        self.width = int(round((float(p('arena_max_x')) - self.ox) / self.res))
        self.height = int(round((float(p('arena_max_y')) - self.oy) / self.res))
        margin = float(p('safety_margin'))
        self.inflate_cyl = float(p('robot_half_width')) + margin
        self.inflate_wall = float(p('robot_corner_radius')) + margin
        self.turn_clearance = float(p('robot_corner_radius')) + margin + float(p('goal_turn_slack'))
        self.soft_band = float(p('soft_band'))
        self.soft_weight = float(p('soft_weight'))
        self.spacing = float(p('waypoint_spacing'))

        self.obstacles = self.load_obstacles(p('map_file'), list(p('ground_truth_landmarks')),
                                             float(p('landmark_radius')))
        self.cost = self.build_costmap()          # 0..100, 100 = lethal
        self.current_pose = None

        self.create_subscription(PoseWithCovarianceStamped, '/filtered_odom', self.pose_callback, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.path_marker_pub = self.create_publisher(Marker, '/planned_path_marker', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/global_costmap', latched)
        self.publish_costmap()
        self.create_timer(2.0, self.publish_costmap)

        free = 100.0 * np.mean(self.cost < LETHAL)
        self.get_logger().info(
            f'Costmap {self.width}x{self.height} @ {self.res * 100:.0f} cm, inflation cylinders '
            f'{self.inflate_cyl:.3f} m / walls {self.inflate_wall:.3f} m, '
            f'{len(self.obstacles)} cylinders, {free:.0f}% free. Send a goal with RViz "2D Goal Pose".')

    # ── Map ───────────────────────────────────────────────────────────────────
    def load_obstacles(self, path, flat, radius):
        if path:
            with open(path) as f:
                data = yaml.safe_load(f)
            obs = [(float(l['position']['x']), float(l['position']['y']), float(l['position']['r']))
                   for l in data.get('landmarks', [])]
            src = path
        else:
            obs = [(float(flat[i]), float(flat[i + 1]), radius) for i in range(0, len(flat) - 1, 2)]
            src = 'measured positions'
        self.get_logger().info(f'Obstacles from {src}: ' +
                               ', '.join(f'({x:.3f}, {y:.3f}, r={r:.3f})' for x, y, r in obs))
        return obs

    def cell_centres(self):
        xs = self.ox + (np.arange(self.width) + 0.5) * self.res
        ys = self.oy + (np.arange(self.height) + 0.5) * self.res
        return np.meshgrid(xs, ys)            # arrays shaped (height, width)

    def build_costmap(self):
        X, Y = self.cell_centres()
        # Distance from each cell centre to the nearest wall and the nearest cylinder surface
        d_wall = np.minimum.reduce([X - self.ox, self.ox + self.width * self.res - X,
                                    Y - self.oy, self.oy + self.height * self.res - Y])
        d_cyl = np.full_like(X, np.inf)
        for cx, cy, r in self.obstacles:
            d_cyl = np.minimum(d_cyl, np.hypot(X - cx, Y - cy) - r)
        self.clearance = np.minimum(d_wall, d_cyl)          # to the nearest surface of anything
        # how far each cell is beyond its required inflation (<= 0 means lethal)
        e = np.minimum(d_wall - self.inflate_wall, d_cyl - self.inflate_cyl)

        cost = np.zeros_like(e)
        cost[e <= 0.0] = LETHAL
        band = (e > 0.0) & (e < self.soft_band)
        cost[band] = 1.0 + 98.0 * (1.0 - e[band] / self.soft_band)
        return cost.astype(np.int8)

    def publish_costmap(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = self.res
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.ox
        msg.info.origin.position.y = self.oy
        msg.info.origin.orientation.w = 1.0
        msg.data = self.cost.flatten().tolist()
        self.map_pub.publish(msg)

    # ── Helpers ───────────────────────────────────────────────────────────────
    def pose_callback(self, msg):
        self.current_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def world_to_grid(self, x, y):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def grid_to_world(self, gx, gy):
        return self.ox + (gx + 0.5) * self.res, self.oy + (gy + 0.5) * self.res

    def inside(self, gx, gy):
        return 0 <= gx < self.width and 0 <= gy < self.height

    def lethal(self, gx, gy):
        return not self.inside(gx, gy) or self.cost[gy, gx] >= LETHAL

    def nearest_free(self, cell, max_r=0.3):
        """If a cell is inside inflation (robot pressed against something), find the nearest free one."""
        if not self.lethal(*cell):
            return cell
        best, best_d = None, None
        rc = int(max_r / self.res)
        for dy in range(-rc, rc + 1):
            for dx in range(-rc, rc + 1):
                c = (cell[0] + dx, cell[1] + dy)
                if not self.lethal(*c) and (best_d is None or dx * dx + dy * dy < best_d):
                    best, best_d = c, dx * dx + dy * dy
        return best

    def line_free(self, a, b):
        """True if the straight segment between two cells stays out of lethal and soft cells
        costlier than its endpoints (so shortcuts never cut closer to obstacles)."""
        (x0, y0), (x1, y1) = a, b
        n = max(abs(x1 - x0), abs(y1 - y0)) * 2 + 1
        limit = max(self.cost[y0, x0], self.cost[y1, x1], 1)
        for i in range(n + 1):
            t = i / n
            gx = int(round(x0 + (x1 - x0) * t))
            gy = int(round(y0 + (y1 - y0) * t))
            if self.lethal(gx, gy) or self.cost[gy, gx] > limit + 10:
                return False
        return True

    # ── Planning ──────────────────────────────────────────────────────────────
    def astar(self, start, goal):
        nbrs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        g = {start: 0.0}
        came = {start: None}
        openq = [(0.0, start)]
        while openq:
            _, cur = heapq.heappop(openq)
            if cur == goal:
                path = []
                while cur is not None:
                    path.append(cur)
                    cur = came[cur]
                return path[::-1]
            for dx, dy in nbrs:
                nb = (cur[0] + dx, cur[1] + dy)
                if self.lethal(*nb):
                    continue
                step = math.hypot(dx, dy) * (1.0 + self.soft_weight * self.cost[nb[1], nb[0]] / 99.0)
                ng = g[cur] + step
                if ng < g.get(nb, math.inf):
                    g[nb] = ng
                    came[nb] = cur
                    heapq.heappush(openq, (ng + math.hypot(goal[0] - nb[0], goal[1] - nb[1]), nb))
        return None

    def shortcut(self, cells):
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self.line_free(cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def resample(self, pts):
        dense = [pts[0]]
        for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
            n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / self.spacing)))
            dense += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(1, n + 1)]
        return dense

    def plan(self, start_xy, goal_xy):
        """Return a list of (x, y) waypoints, or (None, reason)."""
        s = self.nearest_free(self.world_to_grid(*start_xy))
        gcell = self.world_to_grid(*goal_xy)
        if not self.inside(*gcell):
            return None, 'goal is outside the arena'
        d = self.clearance[gcell[1], gcell[0]]
        if self.lethal(*gcell) or d < self.turn_clearance:
            # the robot turns on the spot at the goal, which sweeps its corners
            return None, (f'goal is too close to a wall/cylinder to turn there ({d * 100:.0f} cm clearance, '
                          f'needs >= {self.turn_clearance * 100:.0f} cm)')
        if s is None:
            return None, 'robot is inside an obstacle region and no free cell is nearby'
        cells = self.astar(s, gcell)
        if cells is None:
            return None, 'no path (goal unreachable with this robot radius)'
        pts = [self.grid_to_world(*c) for c in self.shortcut(cells)]
        pts[0] = start_xy if not self.lethal(*self.world_to_grid(*start_xy)) else pts[0]
        pts[-1] = goal_xy
        return self.resample(pts), 'ok'

    def goal_callback(self, msg):
        if self.current_pose is None:
            self.get_logger().warn('Cannot plan: no pose yet (is ekfloc_hardware running?)')
            return
        goal = (msg.pose.position.x, msg.pose.position.y)
        pts, why = self.plan(self.current_pose, goal)
        if pts is None:
            self.get_logger().warn(f'No plan to ({goal[0]:.2f}, {goal[1]:.2f}): {why}')
            return

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        marker = Marker()
        marker.header = path_msg.header
        marker.ns = 'astar_path'
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.02
        marker.color.a = 1.0
        marker.color.g = 1.0
        marker.pose.orientation.w = 1.0
        for x, y in pts:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
            marker.points.append(Point(x=x, y=y, z=0.02))
        path_msg.poses[-1].pose.orientation = msg.pose.orientation   # goal heading for the MPC
        self.path_pub.publish(path_msg)
        self.path_marker_pub.publish(marker)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))
        self.get_logger().info(f'Path to ({goal[0]:.2f}, {goal[1]:.2f}): {length:.2f} m, {len(pts)} waypoints')


def main(args=None):
    rclpy.init(args=args)
    node = AStarHardware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
