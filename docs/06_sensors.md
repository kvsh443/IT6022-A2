# Sensors

## Sensors on the Burger Model

| Sensor | Gazebo type | Rate | Notes |
| --- | --- | --- | --- |
| LiDAR | gpu_lidar | 5 Hz | 360 beams, 0.12 m to 3.5 m, Gaussian noise of 0.01 m, scan plane about 0.18 m above the floor |
| IMU | imu | 200 Hz | provides the heading used by the pose estimate |
| wheel odometry | DiffDrive system | 30 Hz | drifts in heading in Gazebo |
| contact | contact | on contact | added on the base and the LiDAR housing, simulation only |
| depth camera | depth_camera | 10 Hz | optional, added with depth:=true |

## The Low Obstacle Problem

A 2D LiDAR only detects what cuts its scan plane. Any obstacle lower than about 0.18 m is invisible to it.

### Evidence

1. In the lowwall world every strategy drove into a 0.10 m wall, stopped 2.09 m from the goal and recorded no safety violation. Only the contact sensor and the true pose showed the failure.
2. In the house the robot drove into a bookshelf whose base plate is 0.06 m high and whose lowest shelf is at 0.43 m. The scan passed through the gap between them, detected the back panel and treated the space as open.

### Why No Strategy Avoids It

All four strategies decide from the same scan. If an obstacle never appears in the scan, no choice of strategy or parameter can avoid it. This is a limit of the sensor, not of the control law.

## Depth Camera

The depth option combines two steps. Each pixel is compared with the expected floor, and any pixel that does not match the floor becomes a point. The points are then merged into the LiDAR scan, so every strategy receives one scan and no strategy code changes.

The physical Burger carries only the LiDAR and the IMU, so the camera is optional. With depth:=false the node behaves exactly as without the camera.

### Mounting

The launch argument depth:=true adds a depth camera to the copy of the Burger model, 0.045 m ahead of the base origin, 0.13 m above the floor and tilted down by 0.5 rad. It has a 1.5 rad horizontal field of view and 160 by 120 pixels, and runs at 10 Hz.

### Floor Check

The camera height and tilt are fixed, so every pixel has a known ray and a known point where that ray meets the floor. For each pixel the node computes the height of the measured point above the floor.

| Height of the point | Meaning |
| --- | --- |
| between 0.025 m and 0.25 m | an obstacle the robot cannot pass |
| below $-0.03$ m, or no return where floor is expected | a drop such as a stair edge |
| anything else | floor, or an object above the robot |

Only points within 1.2 m ahead are used. A probe in the open world gave floor heights between $-0.005$ m and $-0.001$ m across the whole image, which confirms the geometry and shows that Gazebo returns depth along the optical axis. No world in this study tests drop detection.

### Merging into the Scan

The points are stored in the odometry frame when the image arrives, transformed into the LiDAR frame at the current pose when the next scan arrives and binned by bearing. Each scan beam keeps the smaller of its own range and the closest camera point in its bin. The merged scan is used only inside the navigator. The metrics logger still checks the raw LiDAR data.

### Results

The depth camera runs are reported in [05_results.md](05_results.md).
