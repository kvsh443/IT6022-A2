import bisect
import csv
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage

from tb3_nav_eval import scan_truth

FIELDS = [
    'run_id', 'world', 'strategy', 'heading_source', 'max_linear', 'safe_distance', 'rep',
    'end_reason', 'reached', 'success', 'time_s', 'wall_s', 'rtf', 'path_length_m', 'straight_line_m', 'path_efficiency',
    'min_clearance_m', 'safety_violations', 'collisions', 'contact_s', 'safe_success',
    'final_error_m', 'estimate_error_m',
    'odom_error_m', 'lidar_beams', 'lidar_bias_m', 'lidar_mae_m', 'lidar_rmse_m',
    'lidar_p95_m', 'lidar_miss_rate', 'mean_compute_ms', 'max_compute_ms', 'samples',
]


def dist(a, b):
    if a is None or b is None:
        return float('nan')
    return math.hypot(a[0] - b[0], a[1] - b[1])


class MetricsLogger(Node):

    def __init__(self):
        super().__init__('metrics_logger')
        p = self.declare_parameter
        self.labels = {
            'run_id': str(p('run_id', 'run').value),
            'world': str(p('world', 'open').value),
            'strategy': str(p('strategy', 'gap').value),
            'heading_source': str(p('heading_source', 'imu').value),
            'max_linear': str(p('max_linear', 0.18).value),
            'safe_distance': str(p('safe_distance', 0.35).value),
            'rep': str(p('rep', 0).value),
        }
        self.start = (float(p('start_x', 0.0).value), float(p('start_y', 0.0).value),
                      float(p('start_yaw', 0.0).value))
        self.goal = (float(p('goal_x', 1.0).value), float(p('goal_y', 0.0).value))
        self.timeout = float(p('timeout', 240.0).value)
        self.threshold = float(p('violation_distance', 0.18).value)
        self.success_tol = float(p('success_tolerance', 0.25).value)
        self.robot_name = str(p('robot_name', 'burger').value)
        self.csv_path = str(p('csv_path', '/ws/results/runs.csv').value)
        self.traj_dir = str(p('traj_dir', '/ws/results/traj').value)
        gt_topic = str(p('gt_topic', 'gt_pose').value)
        world_sdf = str(p('world_sdf', '').value)
        self.scan_z = float(p('scan_height', 0.18).value)
        self.scan_offset = float(p('scan_offset_x', -0.032).value)
        self.contact_gap = float(p('contact_gap', 0.5).value)
        self.stall_time = float(p('stall_time', 60.0).value)
        self.stall_radius = float(p('stall_radius', 0.3).value)
        self.obstacles = None
        if world_sdf:
            segments, circles, skipped = scan_truth.load_obstacles(world_sdf, self.scan_z)
            self.obstacles = (segments, circles)
            self.get_logger().info(
                f'scan check uses {len(segments) // 4} boxes and {len(circles)} cylinders, '
                f'skipped {skipped} shapes it cannot ray cast')

        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(PoseStamped, 'nav/pose', self.on_est, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'nav/status', self.on_status, 10)
        self.create_subscription(Float64, 'nav/compute_ms', self.on_compute, 10)
        self.create_subscription(TFMessage, gt_topic, self.on_gt, 10)
        self.bumper_topics = [t for t in str(p('bumper_topics', '').value).split(';') if t]
        for topic in self.bumper_topics:
            self.create_subscription(Contacts, topic, self.on_contact, 10)

        self.t0 = None
        self.odom_xy = None
        self.odom0 = None
        self.est_xy = None
        self.gt_xy = None
        self.traj = []
        self.min_clear = math.inf
        self.violations = 0
        self.in_violation = False
        self.compute = []
        self.gt_hist = deque(maxlen=500)
        self.scan_err = []
        self.scan_expected = 0
        self.scan_missed = 0
        self.collisions = 0
        self.contact_s = 0.0
        self.last_contact = None
        self.anchor = None
        self.wall0 = None
        self.done = False
        self.create_timer(0.2, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def to_world(self, x, y):
        sx, sy, syaw = self.start
        return (sx + math.cos(syaw) * x - math.sin(syaw) * y,
                sy + math.sin(syaw) * x + math.cos(syaw) * y)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.odom0 is None:
            self.odom0 = (p.x, p.y, yaw)
        ox, oy, oyaw = self.odom0
        dx, dy = p.x - ox, p.y - oy
        self.odom_xy = self.to_world(math.cos(-oyaw) * dx - math.sin(-oyaw) * dy,
                                     math.sin(-oyaw) * dx + math.cos(-oyaw) * dy)

    def on_est(self, msg):
        p = msg.pose.position
        self.est_xy = self.to_world(p.x, p.y)
        if self.t0 is None:
            self.t0 = self.now()
            self.wall0 = time.monotonic()
        ref = self.gt_xy if self.gt_xy is not None else self.est_xy
        if not self.traj or dist(ref, self.traj[-1][1:3]) > 0.01:
            o = self.odom_xy or (math.nan, math.nan)
            self.traj.append((round(self.now() - self.t0, 3), ref[0], ref[1],
                              self.est_xy[0], self.est_xy[1], o[0], o[1]))

    def on_gt(self, msg):
        if not msg.transforms:
            return
        named = [tf for tf in msg.transforms if tf.child_frame_id == self.robot_name]
        tf = named[0] if named else msg.transforms[0]
        self.gt_xy = (tf.transform.translation.x, tf.transform.translation.y)
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.gt_hist.append((self.now(), self.gt_xy[0], self.gt_xy[1], yaw))

    def on_contact(self, msg):
        if self.t0 is None or self.done:
            return
        hits = [c for c in msg.contacts
                if 'ground_plane' not in c.collision1.name + c.collision2.name]
        if not hits:
            return
        t = self.now()
        if self.last_contact is None or t - self.last_contact > self.contact_gap:
            self.collisions += 1
            names = {c.collision2.name.split('::')[0] for c in hits}
            self.get_logger().warn(f"collision {self.collisions} with {' '.join(sorted(names))}")
        else:
            self.contact_s += t - self.last_contact
        self.last_contact = t

    def check_scan(self, msg, ranges):
        if self.obstacles is None or len(self.gt_hist) < 2:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        times = [h[0] for h in self.gt_hist]
        i = min(bisect.bisect_left(times, t), len(times) - 1)
        if abs(times[i] - t) > 0.05:
            return
        _, x, y, yaw = self.gt_hist[i]
        ox = x + math.cos(yaw) * self.scan_offset
        oy = y + math.sin(yaw) * self.scan_offset
        angles = yaw + msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        exp = scan_truth.expected_ranges(*self.obstacles, ox, oy, angles)
        visible = (exp > msg.range_min) & (exp < msg.range_max - 0.05)
        got = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        both = visible & got
        self.scan_expected += int(visible.sum())
        self.scan_missed += int((visible & ~got).sum())
        self.scan_err.append(ranges[both] - exp[both])

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        if self.t0 is not None and not self.done:
            self.check_scan(msg, r)
        r = r[np.isfinite(r) & (r >= msg.range_min)]
        if r.size == 0 or self.t0 is None:
            return
        m = float(r.min())
        self.min_clear = min(self.min_clear, m)
        if m < self.threshold and not self.in_violation:
            self.violations += 1
            self.in_violation = True
        elif m > self.threshold + 0.02:
            self.in_violation = False

    def on_compute(self, msg):
        self.compute.append(msg.data)

    def on_status(self, msg):
        if msg.data == 'REACHED' and not self.done and self.t0 is not None:
            self.finish(True)

    def tick(self):
        if self.done or self.t0 is None:
            return
        t = self.now()
        ref = self.gt_xy if self.gt_xy is not None else self.est_xy
        if self.anchor is None or dist(ref, self.anchor[1]) > self.stall_radius:
            self.anchor = (t, ref)
        if t - self.anchor[0] > self.stall_time:
            self.finish(False, 'stalled')
        elif t - self.t0 > self.timeout:
            self.finish(False, 'timeout')

    def finish(self, reached, reason='reached'):
        self.done = True
        sim_s = self.now() - self.t0
        wall_s = time.monotonic() - self.wall0
        xy = np.array([r[1:3] for r in self.traj]) if len(self.traj) > 1 else np.zeros((2, 2))
        length = float(np.sum(np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))))
        straight = dist(self.goal, self.start)
        truth = self.gt_xy if self.gt_xy is not None else self.est_xy
        final_err = dist(truth, self.goal)
        success = reached and final_err <= self.success_tol
        err = np.concatenate(self.scan_err) if self.scan_err else np.zeros(0)
        lidar = {}
        if err.size:
            lidar = {
                'lidar_beams': int(err.size),
                'lidar_bias_m': round(float(np.mean(err)), 4),
                'lidar_mae_m': round(float(np.mean(np.abs(err))), 4),
                'lidar_rmse_m': round(float(np.sqrt(np.mean(err ** 2))), 4),
                'lidar_p95_m': round(float(np.percentile(np.abs(err), 95)), 4),
                'lidar_miss_rate': round(self.scan_missed / max(self.scan_expected, 1), 4),
            }
        contact = {}
        if self.bumper_topics:
            contact = {
                'collisions': self.collisions,
                'contact_s': round(self.contact_s, 2),
                'safe_success': int(success and self.collisions == 0),
            }
        row = dict(self.labels)
        row.update({
            'end_reason': reason,
            'wall_s': round(wall_s, 1),
            'rtf': round(sim_s / wall_s, 3) if wall_s > 0 else '',
            'reached': int(reached),
            'success': int(success),
            'time_s': round(sim_s, 2),
            'path_length_m': round(length, 3),
            'straight_line_m': round(straight, 3),
            'path_efficiency': round(dist(xy[-1], self.start) / length, 3) if success and length > 0 else '',
            'min_clearance_m': round(self.min_clear, 3),
            'safety_violations': self.violations,
            **contact,
            'final_error_m': round(final_err, 3),
            'estimate_error_m': round(dist(self.gt_xy, self.est_xy), 4),
            'odom_error_m': round(dist(self.gt_xy, self.odom_xy), 4),
            **lidar,
            'mean_compute_ms': round(float(np.mean(self.compute)), 3) if self.compute else '',
            'max_compute_ms': round(float(np.max(self.compute)), 3) if self.compute else '',
            'samples': len(self.compute),
        })
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        os.makedirs(self.traj_dir, exist_ok=True)
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        with open(os.path.join(self.traj_dir, f"{self.labels['run_id']}.csv"), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'est_x', 'est_y', 'odom_x', 'odom_y'])
            w.writerows(self.traj)
        self.get_logger().info(f'RESULT {row}')
        raise SystemExit


def main():
    rclpy.init()
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
