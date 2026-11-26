# TurtleBot3 Burger Navigation in ROS 2 and Gazebo

Technical documentation for sensor-based goal navigation of a TurtleBot3 Burger in ROS 2 Jazzy and Gazebo Harmonic.

## Contents

1. [01_platform.md](01_platform.md) describes the Docker setup, GPU use and the demonstration launchers.
2. [02_worlds.md](02_worlds.md) describes the eight Gazebo worlds and their start and goal points.
3. [03_strategies.md](03_strategies.md) describes the four navigation strategies and the changes made to them during testing.
4. [04_measures.md](04_measures.md) defines the performance measures and how each one is computed.
5. [05_results.md](05_results.md) reports the batch experiments and the house runs.
6. [06_sensors.md](06_sensors.md) describes the robot sensors, the low obstacle problem and the optional depth camera.

## Demonstrations

Each launcher in the project folder opens Gazebo with the robot driving. On Windows the `.bat` launchers start Docker Desktop if it is not running. On Ubuntu 24.04 the `.sh` launchers run natively after `tb3_nav_eval/scripts/vm/install_ros.sh` has been run once.

| Windows | Ubuntu | World | Strategy |
| --- | --- | --- | --- |
| run_topo.bat | run_topo.sh | topological corridor map, node 5 to node 18 | gap |
| run_office.bat | run_office.sh | office from the lecture architectural map | gap |
| run_cluttered.bat | run_cluttered.sh | cluttered arena, patrol between start and goal | gap |
| run_maze.bat | run_maze.sh | TurtleBot4 maze, $(0, 0)$ to $(5, -7)$ | tangent |
| run_house.bat | run_house.sh | TurtleBot3 house, goal beside the green bin | tangent |

Only one demonstration runs at a time. A new launcher replaces the open Gazebo window. On Windows, `demo_log.bat` runs the demonstrations one after another and shows the navigator and metrics messages in one log window.
