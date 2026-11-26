import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Float64, String


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class GoalNavigator(Node):

    def __init__(self):
        super().__init__('goal_navigator')
        p = self.declare_parameter
        self.strategy = p('strategy', 'gap').value
        self.max_lin = float(p('max_linear', 0.18).value)
        self.max_ang = float(p('max_angular', 1.5).value)
        self.safe_dist = float(p('safe_distance', 0.35).value)
        self.goal_tol = float(p('goal_tolerance', 0.15).value)
        self.robot_radius = float(p('robot_radius', 0.12).value)
        self.k_ang = float(p('k_angular', 2.0).value)
        self.k_att = float(p('k_attractive', 1.0).value)
        self.k_rep = float(p('k_repulsive', 0.3).value)
        self.influence = float(p('influence_radius', 0.7).value)
        self.use_stamped = bool(p('use_stamped', True).value)
        self.heading_source = str(p('heading_source', 'imu').value)
        self.patrol = bool(p('patrol', False).value)
        rate = float(p('control_rate', 10.0).value)

        sx = float(p('start_x', 0.0).value)
        sy = float(p('start_y', 0.0).value)
        syaw = float(p('start_yaw', 0.0).value)
        gx = float(p('goal_x', 1.0).value)
        gy = float(p('goal_y', 0.0).value)
        self.waypoint_tol = float(p('waypoint_tolerance', 0.3).value)
        wps = [tuple(float(v) for v in w.split(','))
               for w in str(p('waypoints', '').value).split(';') if w.strip()]

        def to_odom(wx, wy):
            dx, dy = wx - sx, wy - sy
            return (math.cos(-syaw) * dx - math.sin(-syaw) * dy,
                    math.sin(-syaw) * dx + math.cos(-syaw) * dy)

        self.route = [to_odom(wx, wy) for wx, wy in wps] + [to_odom(gx, gy)]
        self.goal = self.route.pop(0)
        self.home = (0.0, 0.0)

        msg_type = TwistStamped if self.use_stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'nav/status', 10)
        self.compute_pub = self.create_publisher(Float64, 'nav/compute_ms', 10)
        self.pose_pub = self.create_publisher(PoseStamped, 'nav/pose', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

        self.sensor_timeout = float(p('sensor_timeout', 0.5).value)
        self.scan_offset_x = float(p('scan_offset_x', -0.032).value)
        self.pose = None
        self.last_odom_xy = None
        self.odom0 = None
        self.imu_yaw0 = None
        self.imu_yaw = None
        self.pts = None
        self.last_scan = None
        self.range_max = 3.5
        self.reached = False
        self.mode = 'GOAL'
        self.hit_dist = None
        self.hit_point = None
        self.mline_origin = None
        self.jump = float(p('jump_threshold', 0.4).value)
        self.stall_time = float(p('progress_timeout', 8.0).value)
        self.side = 1.0
        self.best_heur = math.inf
        self.progress_t = None
        self.d_followed = math.inf
        self.headings = np.radians(np.arange(-180, 180, 5))
        self.low = None
        self.rays = None
        if bool(p('use_depth', False).value):
            self.cam = (float(p('depth_x', 0.045).value), float(p('depth_z', 0.13).value),
                        float(p('depth_pitch', 0.5).value), float(p('depth_hfov', 1.5).value))
            self.band = (float(p('depth_min_height', 0.025).value),
                         float(p('depth_max_height', 0.25).value))
            self.drop = float(p('depth_drop', 0.03).value)
            self.depth_range = float(p('depth_range', 1.2).value)
            self.create_subscription(Image, 'depth_camera', self.on_depth, qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.step)
        self.get_logger().info(
            f'strategy={self.strategy} goal_odom=({self.goal[0]:.2f},{self.goal[1]:.2f}) '
            f'waypoints_left={len(self.route)}')

    def on_imu(self, msg):
        yaw = yaw_from_quat(msg.orientation)
        if self.imu_yaw0 is None:
            self.imu_yaw0 = yaw
        self.imu_yaw = wrap(yaw - self.imu_yaw0)

    def on_odom(self, msg):
        p = msg.pose.pose
        odom_yaw = yaw_from_quat(p.orientation)
        if self.odom0 is None:
            self.odom0 = (p.position.x, p.position.y, odom_yaw)
        ox, oy, oyaw = self.odom0
        dx, dy = p.position.x - ox, p.position.y - oy
        rel = (math.cos(-oyaw) * dx - math.sin(-oyaw) * dy,
               math.sin(-oyaw) * dx + math.cos(-oyaw) * dy, wrap(odom_yaw - oyaw))
        if self.heading_source != 'imu' or self.imu_yaw is None or self.pose is None:
            self.pose = rel
        else:
            lx, ly = self.last_odom_xy
            d = ((p.position.x - lx) * math.cos(odom_yaw)
                 + (p.position.y - ly) * math.sin(odom_yaw))
            x, y, yaw = self.pose
            mid = wrap(yaw + 0.5 * wrap(self.imu_yaw - yaw))
            self.pose = (x + d * math.cos(mid), y + d * math.sin(mid), self.imu_yaw)
        self.last_odom_xy = (p.position.x, p.position.y)
        if self.mline_origin is None:
            self.mline_origin = (self.pose[0], self.pose[1])
        out = PoseStamped()
        out.header = msg.header
        out.pose.position.x = self.pose[0]
        out.pose.position.y = self.pose[1]
        out.pose.orientation.z = math.sin(self.pose[2] / 2.0)
        out.pose.orientation.w = math.cos(self.pose[2] / 2.0)
        self.pose_pub.publish(out)

    def floor_rays(self, h, w):
        cx, cz, pitch, hfov = self.cam
        f = 0.5 * w / math.tan(0.5 * hfov)
        ky = np.broadcast_to(-(np.arange(w) - 0.5 * (w - 1))[None, :] / f, (h, w))
        zc = np.broadcast_to(-(np.arange(h) - 0.5 * (h - 1))[:, None] / f, (h, w))
        kx = math.cos(pitch) + math.sin(pitch) * zc
        kz = -math.sin(pitch) + math.cos(pitch) * zc
        floor = np.where(kz < -1e-6, cz / np.maximum(-kz, 1e-6), np.inf)
        near = np.isfinite(floor) & (floor * kx < self.depth_range)
        return kx, ky, kz, np.where(near, floor, 0.0), near

    def on_depth(self, msg):
        if self.pose is None or msg.encoding != '32FC1':
            return
        d = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, -1)[:, :msg.width]
        d = d.astype(float)
        if self.rays is None or self.rays[0].shape != d.shape:
            self.rays = self.floor_rays(msg.height, msg.width)
        kx, ky, kz, floor, near = self.rays
        cx, cz = self.cam[0], self.cam[1]
        seen = np.isfinite(d) & (d > 0.0)
        dd = np.where(seen, d, 0.0)
        h = cz + dd * kz
        lo, hi = self.band
        obstacle = seen & (h > lo) & (h < hi) & (dd * kx < self.depth_range)
        drop = near & (~seen | (h < -self.drop))
        dist = np.concatenate((dd[obstacle], floor[drop]))
        px = cx + dist * np.concatenate((kx[obstacle], kx[drop]))
        py = dist * np.concatenate((ky[obstacle], ky[drop]))
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        self.low = (np.stack((x + c * px - s * py, y + s * px + c * py), axis=1),
                    self.get_clock().now())

    def merge_low(self, r, msg):
        wx, wy = self.low[0][:, 0], self.low[0][:, 1]
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        lx = c * (wx - x) + s * (wy - y) - self.scan_offset_x
        ly = -s * (wx - x) + c * (wy - y)
        idx = np.round((np.arctan2(ly, lx) - msg.angle_min) / msg.angle_increment)
        r = np.where(np.isfinite(r) & (r >= msg.range_min), r, np.inf)
        np.minimum.at(r, idx.astype(int) % r.size, np.maximum(np.hypot(lx, ly), msg.range_min))
        return r

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        if (self.low is not None and self.pose is not None and self.low[0].size
                and (self.get_clock().now() - self.low[1]).nanoseconds * 1e-9 < self.sensor_timeout):
            r = self.merge_low(r, msg)
        a = msg.angle_min + msg.angle_increment * np.arange(r.size)
        valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        self.range_max = msg.range_max
        self.angle_inc = msg.angle_increment
        self.r = r[valid]
        self.a = np.arctan2(np.sin(a[valid]), np.cos(a[valid]))
        full = np.where(np.isfinite(r), r, msg.range_max)
        self.full_r = np.clip(full, msg.range_min, msg.range_max)
        self.full_a = np.arctan2(np.sin(a), np.cos(a))
        self.pts = np.stack((self.r * np.cos(self.a) + self.scan_offset_x,
                             self.r * np.sin(self.a)), axis=1)
        self.last_scan = self.get_clock().now()

    def sector_min(self, lo_deg, hi_deg):
        lo, hi = math.radians(lo_deg), math.radians(hi_deg)
        m = (self.a >= lo) & (self.a <= hi)
        return float(self.r[m].min()) if m.any() else self.range_max

    def free_distance(self, headings):
        h = np.atleast_1d(headings)
        if self.pts.shape[0] == 0:
            return np.full(h.shape, self.range_max)
        c, s = np.cos(h)[:, None], np.sin(h)[:, None]
        x, y = self.pts[:, 0][None, :], self.pts[:, 1][None, :]
        along = x * c + y * s
        lat = np.abs(-x * s + y * c)
        blocked = (along > 0.0) & (lat < self.robot_radius + 0.05)
        along = np.where(blocked, along, self.range_max)
        return along.min(axis=1)

    def publish_cmd(self, v, w):
        if self.use_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            t = msg.twist
        else:
            msg = Twist()
            t = msg
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def speed_scale(self):
        front = self.sector_min(-30, 30)
        return clamp((front - self.robot_radius) / self.safe_dist, 0.0, 1.0)

    def control_gap(self, goal_bearing, goal_dist):
        free = self.free_distance(self.headings)
        need = min(goal_dist, self.safe_dist + self.robot_radius)
        if self.free_distance(goal_bearing)[0] >= need:
            target = goal_bearing
        else:
            ok = free >= self.safe_dist + self.robot_radius
            if not ok.any():
                return 0.0, self.max_ang * 0.5
            cost = np.abs(np.arctan2(np.sin(self.headings - goal_bearing),
                                     np.cos(self.headings - goal_bearing)))
            cost = cost + 0.2 * np.abs(self.headings)
            cost[~ok] = np.inf
            target = float(self.headings[int(np.argmin(cost))])
        w = clamp(self.k_ang * target, -self.max_ang, self.max_ang)
        v = self.max_lin * max(0.0, math.cos(target)) ** 2 * self.speed_scale()
        return v, w

    def control_apf(self, goal_bearing, goal_dist):
        fx = self.k_att * math.cos(goal_bearing) * min(goal_dist, 1.0)
        fy = self.k_att * math.sin(goal_bearing) * min(goal_dist, 1.0)
        m = self.r < self.influence
        if m.any():
            r, a = self.r[m], self.a[m]
            mag = self.k_rep * (1.0 / r - 1.0 / self.influence) / (r * r) * self.angle_inc
            fx -= float(np.sum(mag * np.cos(a)))
            fy -= float(np.sum(mag * np.sin(a)))
        target = math.atan2(fy, fx)
        w = clamp(self.k_ang * target, -self.max_ang, self.max_ang)
        v = self.max_lin * max(0.0, math.cos(target)) ** 2 * self.speed_scale()
        return v, w

    def distance_to_mline(self, x, y):
        ox, oy = self.mline_origin
        gx, gy = self.goal
        dx, dy = gx - ox, gy - oy
        n = math.hypot(dx, dy)
        return abs(dy * (x - ox) - dx * (y - oy)) / n if n > 1e-6 else math.hypot(x - ox, y - oy)

    def control_bug2(self, goal_bearing, goal_dist):
        x, y, _ = self.pose
        front = self.sector_min(-25, 25)
        if self.mode == 'GOAL':
            if front < self.safe_dist:
                self.mode = 'WALL'
                self.hit_dist = goal_dist
                self.hit_point = (x, y)
            else:
                w = clamp(self.k_ang * goal_bearing, -self.max_ang, self.max_ang)
                v = self.max_lin * max(0.0, math.cos(goal_bearing)) ** 2 * self.speed_scale()
                return v, w
        left_hit = math.hypot(x - self.hit_point[0], y - self.hit_point[1]) > 0.3
        on_mline = self.distance_to_mline(x, y) < 0.1
        closer = goal_dist < self.hit_dist - 0.1
        clear = self.free_distance(goal_bearing)[0] >= min(goal_dist, self.safe_dist + 0.1)
        if left_hit and on_mline and closer and clear:
            self.mode = 'GOAL'
            return 0.0, 0.0
        return self.follow_wall(1.0)

    def follow_wall(self, side):
        if self.sector_min(-25, 25) < self.safe_dist:
            return 0.0, side * self.max_ang * 0.6
        m = (side * self.a < 0.5) & (self.r < 1.5 * self.safe_dist)
        if not m.any():
            return self.max_lin * 0.5, -side * self.max_ang * 0.4
        i = int(np.argmin(np.where(m, self.r, np.inf)))
        tangent = wrap(self.a[i] + side * (math.pi / 2.0 + 5.0 * (self.safe_dist - self.r[i])))
        w = clamp(self.k_ang * tangent, -self.max_ang, self.max_ang)
        v = self.max_lin * 0.7 * max(0.0, math.cos(tangent)) ** 2 * self.speed_scale()
        return v, w

    def endpoints(self, gx, gy):
        r, a = self.full_r, self.full_a
        nxt = np.roll(np.arange(r.size), -1)
        idx = np.nonzero(np.abs(r[nxt] - r) > self.jump)[0]
        if idx.size == 0:
            return None
        near = np.where(r[idx] < r[nxt[idx]], idx, nxt[idx])
        far = np.where(near == idx, nxt[idx], idx)
        rn = r[near]
        toward = np.sign(np.arctan2(np.sin(a[far] - a[near]), np.cos(a[far] - a[near])))
        heading = a[near] + toward * np.arctan2(self.robot_radius + 0.15, rn)
        tx, ty = rn * np.cos(heading), rn * np.sin(heading)
        heur = rn + np.hypot(gx - tx, gy - ty)
        free = self.free_distance(heading)
        heur[free < np.minimum(rn, 0.5)] = np.inf
        k = int(np.argmin(heur))
        return (float(heading[k]), float(heur[k])) if np.isfinite(heur[k]) else None

    def reach_distance(self, gx, gy):
        d = np.maximum(self.full_r - self.robot_radius - 0.1, 0.0)
        return float(np.min(np.hypot(gx - d * np.cos(self.full_a), gy - d * np.sin(self.full_a))))

    def control_tangent(self, goal_bearing, goal_dist):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.progress_t is None:
            self.progress_t = now
        gx, gy = goal_dist * math.cos(goal_bearing), goal_dist * math.sin(goal_bearing)
        visible = self.free_distance(goal_bearing)[0] >= goal_dist
        reach = 0.0 if visible else self.reach_distance(gx, gy)
        if self.mode == 'WALL':
            if visible or reach < self.d_followed - 0.3:
                self.mode = 'GOAL'
                self.best_heur = math.inf
                self.progress_t = now
            else:
                self.d_followed = min(self.d_followed, reach)
                return self.follow_wall(self.side)
        if visible:
            target, heur = goal_bearing, goal_dist
        else:
            best = self.endpoints(gx, gy)
            if best is None:
                return self.control_gap(goal_bearing, goal_dist)
            target, heur = best
        if heur < self.best_heur - 0.05:
            self.best_heur = heur
            self.progress_t = now
        elif now - self.progress_t > self.stall_time:
            i = int(np.argmin(self.r))
            options = np.array([self.a[i] + math.pi / 2.0, self.a[i] - math.pi / 2.0])
            turn = np.abs(np.arctan2(np.sin(options - target), np.cos(options - target)))
            self.side = 1.0 if turn[0] <= turn[1] else -1.0
            self.mode = 'WALL'
            self.d_followed = reach
            return self.follow_wall(self.side)
        w = clamp(self.k_ang * target, -self.max_ang, self.max_ang)
        v = self.max_lin * max(0.0, math.cos(target)) ** 2 * self.speed_scale()
        return v, w

    def step(self):
        if self.pose is None or self.pts is None:
            return
        if (self.get_clock().now() - self.last_scan).nanoseconds * 1e-9 > self.sensor_timeout:
            self.publish_cmd(0.0, 0.0)
            self.status_pub.publish(String(data='RUNNING STALE'))
            return
        t0 = time.perf_counter()
        x, y, yaw = self.pose
        gx, gy = self.goal
        goal_dist = math.hypot(gx - x, gy - y)
        goal_bearing = wrap(math.atan2(gy - y, gx - x) - yaw)
        if self.route and goal_dist < self.waypoint_tol:
            self.goal = self.route.pop(0)
            self.mode = 'GOAL'
            self.best_heur = math.inf
            self.progress_t = None
            self.mline_origin = (x, y)
            self.status_pub.publish(String(data='WAYPOINT'))
            self.get_logger().info(f'waypoint reached, next ({self.goal[0]:.2f},{self.goal[1]:.2f})')
            return
        if self.patrol and goal_dist < self.goal_tol:
            self.publish_cmd(0.0, 0.0)
            self.status_pub.publish(String(data='REACHED'))
            self.goal, self.home = self.home, self.goal
            self.mode = 'GOAL'
            self.best_heur = math.inf
            self.progress_t = None
            self.mline_origin = (x, y)
            self.get_logger().info(f'patrol next goal ({self.goal[0]:.2f},{self.goal[1]:.2f})')
            return
        if self.reached or goal_dist < self.goal_tol:
            self.reached = True
            self.publish_cmd(0.0, 0.0)
            self.status_pub.publish(String(data='REACHED'))
            return
        if self.strategy == 'apf':
            v, w = self.control_apf(goal_bearing, goal_dist)
        elif self.strategy == 'bug2':
            v, w = self.control_bug2(goal_bearing, goal_dist)
        elif self.strategy == 'tangent':
            v, w = self.control_tangent(goal_bearing, goal_dist)
        else:
            v, w = self.control_gap(goal_bearing, goal_dist)
        self.publish_cmd(v, w)
        self.compute_pub.publish(Float64(data=(time.perf_counter() - t0) * 1000.0))
        self.status_pub.publish(String(data=f'RUNNING {self.mode}'))


def main():
    rclpy.init()
    node = GoalNavigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            try:
                node.publish_cmd(0.0, 0.0)
            except Exception:
                pass
            rclpy.shutdown()


if __name__ == '__main__':
    main()
