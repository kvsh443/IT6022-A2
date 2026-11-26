# Platform and Docker Setup

## Software Stack

The system runs on ROS 2 Jazzy with Gazebo Harmonic (gz sim 8) and the TurtleBot3 Burger model from the `ros-jazzy-turtlebot3-gazebo` package. The ROS and Gazebo sides communicate through ros_gz_bridge.

## Docker Image

On Windows all components run inside one image called `tb3-gz-jazzy`, built from [docker/Dockerfile](../docker/Dockerfile).

### Base and Packages

The base is the official `osrf/ros:jazzy-desktop` image. The Dockerfile adds `ros-jazzy-ros-gz` for Gazebo and the bridge, the TurtleBot3 Gazebo, description and teleop packages, matplotlib and pandas for analysis, and xvfb. It sets TURTLEBOT3_MODEL to burger, sources ROS in the shell startup file and sets the working folder to /ws.

### Build Command

```bash
docker build -t tb3-gz-jazzy docker
```

## Mounted Folders

The image holds no project code. Each container mounts two folders from the host.

1. tb3_nav_eval is mounted at /ws/src/tb3_nav_eval and holds the ROS package.
2. results is mounted at /ws/results and receives the CSV files and trajectories.

Changes on the host are visible in the container immediately. A colcon build inside the container installs the package to /ws/install.

## Containers

### tb3test

This container runs the experiments without a window. Gazebo starts in server mode only. [run_one.sh](../tb3_nav_eval/scripts/run_one.sh) runs one experiment and [run_batch.sh](../tb3_nav_eval/scripts/run_batch.sh) runs the full set. Before each run the script stops any Gazebo, bridge, navigator or logger process left from the previous run, so that a leftover server cannot affect the next result.

### tb3demo

This container shows the Gazebo window. [demo.ps1](../tb3_nav_eval/scripts/demo.ps1) creates it, builds the package and starts the launch file with the GUI enabled. The Gazebo window is a required process, so closing the window stops the container.

### Isolation

Both containers can run ROS and Gazebo at the same time. Without isolation each one receives the other's topics, which corrupts the measurements. run_one.sh therefore sets ROS_DOMAIN_ID to 42 and GZ_PARTITION to batch, which gives the test container its own ROS and Gazebo channels.

## Gazebo Window on Windows

Docker Desktop has no display of its own. demo.ps1 uses the WSLg display of Windows by mounting its X11 and Wayland sockets and setting the display variables.

```text
-v /run/desktop/mnt/host/wslg/.X11-unix:/tmp/.X11-unix
-v /run/desktop/mnt/host/wslg:/mnt/wslg
-e DISPLAY=:0 -e WAYLAND_DISPLAY=wayland-0
-e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir -e QT_QPA_PLATFORM=xcb
```

The window size, position and plugins are fixed by [demo_gui.config](../tb3_nav_eval/config/demo_gui.config).

## Performance Settings

### CPU and Memory Limit

The Docker virtual machine takes its limits from the .wslconfig file in the Windows user folder. With 2 CPUs and 2 GB, Gazebo, the bridges, both Python nodes and the GUI share two threads, and the simulation runs at 0.15 to 0.26 of real time with the window open. The following settings give the virtual machine 8 CPUs and 8 GB.

```ini
[wsl2]
swap=8589934592
memory=8589934592
processors=8
dnsTunneling=false
```

The change takes effect after wsl --shutdown and a Docker Desktop restart.

### GPU Rendering

Gazebo draws its window and renders the gpu_lidar sensor through OpenGL. Without GPU access the containers fall back to software rendering on the CPU, and the window alone uses about 190 percent CPU. WSL exposes the GPU through the /dev/dxg device and the Mesa d3d12 driver, so both containers start with the following options.

```text
--device /dev/dxg
-v /usr/lib/wsl:/usr/lib/wsl:ro
-e LD_LIBRARY_PATH=/usr/lib/wsl/lib
-e GALLIUM_DRIVER=d3d12
-e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
```

The last option selects the discrete NVIDIA GPU over the integrated GPU. The flag --gpus all is not needed, because it only exposes CUDA and Gazebo does not use CUDA.

### Measured Effect

| Run | 2 CPUs and software rendering | 8 CPUs and GPU |
| --- | --- | --- |
| open world, gap | 0.72 of real time | 0.99 of real time |
| house world, gap | 0.15 to 0.26 of real time | 0.60 of real time |

The open world reaches the real time limit set in the world file. The house remains slower because its many collision shapes make the Gazebo server the bottleneck at about 170 percent CPU.

### Known Issue

The Gazebo GUI can exit with code 139 while the Mesa d3d12 driver starts, when other applications hold most of the GPU memory. A second launch normally succeeds. demo_log.ps1 restarts a demonstration up to three times for this reason.

## Launchers

Each Windows launcher in the project folder calls [demo.bat](../tb3_nav_eval/scripts/demo.bat), which starts Docker Desktop if needed, waits up to 3 minutes for the engine and then runs demo.ps1 with the arguments for one world. Each Ubuntu launcher calls [demo.sh](../tb3_nav_eval/scripts/demo.sh), which builds the package in /ws and starts the same launch file natively. The world and strategy of each launcher are listed in the [README](README.md).

## Ubuntu 24.04

[install_ros.sh](../tb3_nav_eval/scripts/vm/install_ros.sh) installs ROS 2 Jazzy, Gazebo Harmonic and the TurtleBot3 packages and creates the /ws workspace. Docker is not used on Ubuntu.

## Real Robot

The same [goal_navigator.py](../tb3_nav_eval/tb3_nav_eval/goal_navigator.py) is written to drive the physical Burger. With the launch argument mode set to real, the launch file skips Gazebo, uses wall clock time and takes the goal relative to the start pose. The physical robot does not use Docker.
