# Navigation Strategies

All four strategies are implemented in one node, [goal_navigator.py](../tb3_nav_eval/tb3_nav_eval/goal_navigator.py), and are selected with the strategy launch argument. They use only the LiDAR scan and the robot pose estimate. None of them uses a map of the world.

## Shared Parts

### Topics

The node subscribes to scan, odom and imu and publishes cmd_vel as TwistStamped, which matches both the Gazebo bridge and the physical Burger. It also publishes nav/status, nav/pose and nav/compute_ms for the metrics logger.

### Pose Estimate

Wheel odometry on the simulated Burger drifts strongly in heading. The node therefore takes the heading from the IMU and the distance from wheel odometry, and integrates the two at the mid angle of each step. Each step distance is the odometry displacement projected on the odometry heading, so wheel jitter during a turn on the spot cancels instead of adding up as forward motion. The heading_source argument selects plain odometry for comparison.

### Default Parameters

| Parameter | Value |
| --- | --- |
| max_linear | 0.18 m/s |
| max_angular | 1.5 rad/s |
| safe_distance | 0.35 m |
| goal_tolerance | 0.15 m |
| robot_radius | 0.12 m |
| control_rate | 10 Hz |

## gap

The node tests headings every 5 degrees and keeps those where a corridor wider than the robot is free for at least the safe distance. If the goal heading is free, the robot drives straight at the goal. Otherwise it takes the free heading closest to the goal, with a small penalty on large turns. Speed decreases with the clearance ahead.

The strategy is greedy. It selects the free direction nearest the goal at every step, so it can pass side doors and stop in dead-end corners.

## apf

An artificial potential field. The goal attracts the robot with a force that stops growing beyond 1 m, and every LiDAR return within 0.7 m repels it with an inverse distance term. The robot steers along the sum of the forces. It becomes trapped where attraction and repulsion cancel.

## bug2

The robot drives along the m-line from start to goal until an obstacle blocks the front within the safe distance. It then follows the obstacle with the obstacle on its right. It leaves the obstacle only when it is back on the m-line, closer to the goal than the hit point and has a clear view of the goal.

### Wall Following

The wall follower tracks the closest return within 1.5 times the safe distance and uses a correction gain of 5, which holds the curve around a small cylinder. An earlier version tracked any return within 0.7 m and switched between neighbouring obstacles.

## tangent

Tangent Bug, after Kamon, Rivlin and Rimon. It was added because gap following failed in the house, and it is also sensor-based and needs no waypoints.

### Motion to Goal

The node finds every jump larger than 0.4 m in the scan. Each jump marks the edge of an obstacle, such as a door jamb. For each edge the node aims slightly past the edge on the open side and scores the edge by the distance to the edge plus the straight line distance from the edge to the goal. The robot drives towards the edge with the lowest score, or straight at the goal when the goal is in clear view.

### Boundary Following

If the best score does not improve by at least 0.05 m for 8 s, the robot is in a local minimum and starts following the nearest obstacle. It records $d_{followed}$, the smallest distance between the goal and any free point the LiDAR has seen while following. It leaves the wall when it sees a free point more than 0.3 m closer to the goal than $d_{followed}$, or when the goal itself is in clear view.

### Changes Made During Testing

1. The first version compared the visible free point with the distance from the robot to the goal. From the house corridor the LiDAR could see floor 1.2 m from the goal while the robot was 1.8 m away, so the robot left the wall almost immediately and oscillated between the two modes. The node now compares against $d_{followed}$, as the algorithm specifies.
2. The first version followed the wall on the side with more room, which produced a detour west around the whole house. The node now follows the wall on the side that requires the least turning from the edge it was heading for.
3. In the maze the robot followed a wall 0.64 m past a visible goal and did not leave it. The leave rule needs a free point 0.3 m closer than $d_{followed}$, and once $d_{followed}$ is below 0.3 m no point can satisfy it. The robot now also leaves the wall whenever the goal itself is in clear view.

### Shared Wall Follower

Bug2 and tangent share follow_wall, which takes the side as an argument. Bug2 always uses the right-hand side, so its behaviour is unchanged.
