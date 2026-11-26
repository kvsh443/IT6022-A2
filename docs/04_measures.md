# Performance Measures

Every measure below is recorded per run by [metrics_logger.py](../tb3_nav_eval/tb3_nav_eval/metrics_logger.py) and appended to runs.csv. The full trajectory of each run is written to the traj folder.

## Summary

| Measure | Columns in runs.csv |
| --- | --- |
| task completion rate | success and safe_success |
| navigation time | time_s |
| distance travelled | path_length_m |
| number of collisions | collisions and contact_s |
| path length | path_length_m against straight_line_m as path_efficiency |
| position error | final_error_m |
| sensor accuracy | lidar_mae_m and related columns, estimate_error_m, odom_error_m |
| computational response | mean_compute_ms and max_compute_ms |

## Ground Truth

The true robot pose comes from the Gazebo topic /world/name/dynamic_pose/info, bridged into ROS. The robot is the first transform in each message. Every error and path measure uses this true pose, not the estimate of the robot.

## Success

reached means that the navigator estimates it is within 0.15 m of the goal. success means reached with the true pose within 0.25 m of the goal. The distinction is needed because in the lowwall world the robot reported arrival while it was 2 m away. safe_success additionally requires zero collisions.

## Collisions

Contact sensors are added at launch time to a copy of the stock Burger model, on the base collision box and on the LiDAR housing. The world loads the Contact system, and the bridge passes the contact topics to the logger. A new collision is counted when contact starts after at least 0.5 s without contact. contact_s is the total time in contact.

safety_violations is a separate LiDAR measure. It counts how often the closest return drops below 0.18 m. It is kept because the physical Burger has no bumper.

## Path

path_length_m is the summed length of the true trajectory. path_efficiency is the straight distance from the start to the final position divided by the path length, and is given only for successful runs.

## Pose Estimate Accuracy

estimate_error_m is the distance between the fused estimate of the navigator and the true pose at the end of the run. odom_error_m is the same distance for plain wheel odometry. Both are expressed relative to the first odometry message, so the node can start anywhere.

## LiDAR Accuracy

[scan_truth.py](../tb3_nav_eval/tb3_nav_eval/scan_truth.py) reads the world file, follows included and nested models and keeps every box and cylinder that cuts the scan plane at 0.18 m. For each scan the logger takes the true pose closest in time, ray casts all 360 beams against those shapes and compares the result with the measured ranges.

| Column | Meaning |
| --- | --- |
| lidar_bias_m | mean of measured minus expected range |
| lidar_mae_m | mean absolute error |
| lidar_rmse_m | root mean square error |
| lidar_p95_m | 95th percentile of the absolute error |
| lidar_miss_rate | share of beams that should hit an obstacle but returned nothing |

Mesh shapes are skipped, so a beam that hits a mesh appears as a large negative error. lidar_p95_m is the more robust figure in worlds with meshes.

## Computational Response

The navigator times each control step and publishes the result on nav/compute_ms. The logger keeps the mean and the maximum. The timer uses wall clock time, so the values include any wait for a shared CPU and are higher when the Gazebo window runs at the same time.

## Run End

A run ends when the navigator reports arrival, when the true pose stays within 0.3 m for 60 s, which is logged as stalled, or when the time limit passes. Each run also records wall_s and rtf, so the simulation speed of every run is known.
