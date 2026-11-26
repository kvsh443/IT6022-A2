import math
import subprocess
import sys

import rclpy
from tf2_msgs.msg import TFMessage

from tb3_nav_eval import topo_map

goal_node = int(sys.argv[1])
strategy = sys.argv[2] if len(sys.argv) > 2 else 'gap'
world = sys.argv[3] if len(sys.argv) > 3 else 'topo'

rclpy.init()
node = rclpy.create_node('goto_pose_reader')
pose = {}


def on_gt(msg):
    if msg.transforms and not pose:
        t = msg.transforms[0].transform
        q = t.rotation
        pose['x'], pose['y'] = t.translation.x, t.translation.y
        pose['yaw'] = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


node.create_subscription(TFMessage, f'/world/{world}/dynamic_pose/info', on_gt, 10)
while not pose:
    rclpy.spin_once(node, timeout_sec=1.0)
node.destroy_node()
rclpy.shutdown()

here = min(topo_map.NODES, key=lambda n: math.dist(topo_map.node_xy(n), (pose['x'], pose['y'])))
nodes = topo_map.route(here, goal_node)
pts = [topo_map.node_xy(n) for n in nodes]
print(f"robot at ({pose['x']:.2f}, {pose['y']:.2f}) nearest node {here}")
print(f"topological route {' -> '.join(map(str, nodes))}", flush=True)
waypoints = ';'.join(f'{x:.3f},{y:.3f}' for x, y in pts[:-1])
subprocess.run([
    'ros2', 'run', 'tb3_nav_eval', 'goal_navigator', '--ros-args',
    '-p', 'use_sim_time:=true', '-p', f'strategy:={strategy}',
    '-p', f"start_x:={pose['x']}", '-p', f"start_y:={pose['y']}", '-p', f"start_yaw:={pose['yaw']}",
    '-p', f'goal_x:={pts[-1][0]}', '-p', f'goal_y:={pts[-1][1]}',
    '-p', f'waypoints:={waypoints}',
])
