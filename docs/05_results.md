# Results

All times are in simulation seconds. The raw data is in the results folder.

## Batch Experiments

[run_batch.sh](../tb3_nav_eval/scripts/run_batch.sh) ran 87 headless runs with three repeats per setting. The raw data is in results/batch/runs.csv. The batch covers gap, APF and Bug2 and ran at 0.71 to 0.95 of real time with a limit of two CPUs.

Means in the tables use successful runs for time, path and efficiency and all runs for the other columns.

### Base Study

Default parameters, IMU heading, three worlds.

| World | Strategy | Success | Time s | Path m | Efficiency | Min clearance m | Collisions | Final error m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| open | gap | 3 of 3 | 31.7 | 5.50 | 0.99 | 0.89 | 0 | 0.19 |
| open | apf | 3 of 3 | 31.6 | 5.49 | 1.00 | 0.89 | 0 | 0.18 |
| open | bug2 | 3 of 3 | 31.4 | 5.47 | 1.00 | 0.90 | 0 | 0.20 |
| cluttered | gap | 3 of 3 | 34.5 | 5.70 | 0.96 | 0.17 | 0 | 0.20 |
| cluttered | apf | 0 of 3 | | | | 0.14 | 0 | 2.98 |
| cluttered | bug2 | 0 of 3 | | | | 0.19 | 0 | 2.04 |
| trap | gap | 0 of 3 | | | | 0.13 | 1.0 | 1.83 |
| trap | apf | 0 of 3 | | | | 0.28 | 0 | 2.01 |
| trap | bug2 | 0 of 3 | | | | 0.29 | 0 | 0.33 |

The three strategies perform almost identically in open space. In clutter only gap succeeds. APF stalls in a local minimum in every run. In the trap, Bug2 reported arrival in all three runs, but pose drift left it 0.33 m from the goal on average, outside the 0.25 m limit. Gap stalls in the trap with about 15 safety violations and one wall contact per run.

### Speed Study

Cluttered world, safe distance 0.35 m.

| Strategy | 0.10 m/s | 0.18 m/s | 0.22 m/s |
| --- | --- | --- | --- |
| gap success | 1 of 3 | 3 of 3 | 3 of 3 |
| gap time s | 59.5 | 34.5 | 28.4 |
| apf success | 0 of 3 | 0 of 3 | 0 of 3 |
| bug2 success | 0 of 3 | 0 of 3 | 0 of 3 |

Gap becomes faster with speed and keeps a path of about 5.7 m. At 0.10 m/s all three gap runs reported arrival, but two ended 0.40 m and 0.26 m from the goal. A longer run allows more time for the estimate to drift, which is a likely cause that this study does not test on its own.

### Safe Distance Study

Cluttered world, 0.18 m/s.

| Strategy | 0.25 m | 0.35 m | 0.50 m |
| --- | --- | --- | --- |
| gap success | 2 of 3 | 3 of 3 | 3 of 3 |
| apf success | 0 of 3 | 0 of 3 | 0 of 3 |
| bug2 success | 0 of 3 | 0 of 3 | 1 of 3 |

The one Bug2 success at 0.50 m took 136.7 s over 15.5 m, an efficiency of 0.35. The one gap failure at 0.25 m ended 0.29 m from the goal, just outside the limit.

### Heading Source Study

Cluttered world, wheel odometry only for heading.

| Strategy | Reached | Success | Final error m | Estimate error m |
| --- | --- | --- | --- | --- |
| gap | 3 of 3 | 0 of 3 | 1.72 | 1.84 |
| apf | 3 of 3 | 0 of 3 | 5.21 | 5.19 |
| bug2 | 0 of 3 | 0 of 3 | 4.77 | 0.57 |

With odometry heading, gap success drops from 3 of 3 to 0 of 3. Gap and APF stop where they estimate the goal to be, 1.7 m and 5.2 m from the true goal. With IMU heading the gap estimate error in the same world is 0.10 m.

### Low Wall Study

All nine runs reported arrival and none succeeded. Each run hit the 0.10 m wall once, the minimum LiDAR clearance stayed at 0.91 m and no safety violation was recorded. The robot pushed against the wall while its wheel odometry kept counting and stopped 2.09 m from the goal. Only the contact sensor and the true pose show the failure.

### Office and Topological Map

| World | Strategy | Reached | Success | Time s | Path m | Collisions | Final error m |
| --- | --- | --- | --- | --- | --- | --- | --- |
| office | gap | 3 of 3 | 3 of 3 | 29.6 | 4.63 | 0 | 0.22 |
| topo | gap | 3 of 3 | 0 of 3 | | | 0 | 0.29 |

The topological route from node 5 to node 18 is about 13.5 m. The robot passed every node and stopped where it estimated node 18 to be, 0.29 m away on average, just outside the success limit. Over this route plain odometry drifted 4.8 m, while the fused estimate drifted 0.30 m.

### Sensor and Compute Figures

Across the batch settings the LiDAR mean absolute error was 0.01 to 0.03 m and the 95th percentile error 0.02 to 0.04 m, consistent with the 0.01 m noise in the Burger model. The mean control step took 0.6 to 4.1 ms, well inside the 100 ms available at 10 Hz. Nine of the 87 runs had at least one step longer than 100 ms, the longest about 7.5 s of wall clock time.

## House Runs

Single runs made with 8 CPUs and GPU rendering.

### Goal at 5.0, 2.5

| Strategy | End | Time s | Path m | Collisions |
| --- | --- | --- | --- | --- |
| gap | success, 0.12 m from the goal | 51.4 | 8.17 | 0 |
| apf | stalled | 142.0 | 13.06 | 0 |
| bug2 | timeout | 300.2 | 36.24 | 0 |

Gap found the door because the goal lay up and to the left of it. APF slid along the outside of the long wall, missed the door and stalled in the corner at $(4.2, -0.7)$. Bug2 turned west at the wall and followed the outside of the whole house until the time limit.

### Goal at 6.5, 1.5

Gap was run six times. Three runs succeeded in 52.0 to 57.1 s, and three stalled after 110 to 176 s. In the stalled runs, sliding east along the wall stayed closer to the goal direction than turning into the door, and the robot stopped in the corner at about $(4.5, -0.6)$. The runs used different computer settings and display modes, so they show that gap is unreliable for this goal but do not give a controlled success rate. Tangent Bug succeeded in its single run in 52.2 s over 8.90 m, with no collision and a final error of 0.10 m.

### Tangent Bug in the Arena Worlds

| World | End | Time s | Path m | Collisions | Final error m |
| --- | --- | --- | --- | --- | --- |
| open | success | 31.7 | 5.50 | 0 | 0.19 |
| cluttered | success | 35.2 | 5.80 | 0 | 0.16 |
| trap | reached, outside limit | 35.5 | 5.02 | 0 | 0.30 |

Tangent Bug escapes the trap. Its only miss is the 0.30 m final error caused by estimate drift.

### Goal Beside the Green Bin

The first Tangent Bug version oscillated at the east end of the corridor. The second version followed the walls west around the house and stalled after 32.8 m against a bookshelf at $(-6.6, 4.8)$, with one collision and 58 s of contact. The bookshelf has a 0.06 m base plate below the LiDAR plane, so the scan passes through to the back panel and treats the space as open floor. The third version, with the wall side change, went through the door, turned west at about 31 s, followed the walls around the west half of the house and stalled against the same bookshelf after 33.0 m and 364 s, with one collision and 60 s of contact. The side rule did not change the outcome, because the robot was already heading for a west edge when it began to follow the wall.

A fourth version scored only the two edges of the obstacle that blocks the straight line to the goal, as in the original Tangent Bug paper. At the doorway the two edges are the west and east corners of the south wall of the bin room, with nearly equal scores of 3.32 and 3.35. The robot again went west and timed out against the bookshelf after 400 s and 35.4 m, with 54 s of contact. The same version also timed out in the trap, 3.21 m from the goal, while the cluttered world still succeeded in 32.6 s. This version was removed.

The bin goal shows two separate limits. From the corridor nothing in the scan indicates that the only door to the bin room is at its north-east corner, and the bookshelf base is below the scan plane, so the robot cannot see what stops it.

## Depth Camera Runs

Single runs with depth:=true.

| World | Strategy | End | Time s | Path m | Collisions | Contact s | Final error m |
| --- | --- | --- | --- | --- | --- | --- | --- |
| open | gap | success | 31.8 | 5.50 | 0 | 0 | 0.19 |
| lowwall | gap | stalled | 102.6 | 7.28 | 11 | 6.3 | 2.29 |
| lowwall | tangent | stalled | 131.2 | 10.49 | 4 | 2.0 | 2.79 |
| house, bin goal | tangent | timeout | 600.2 | 62.46 | 5 | 5.2 | 0.74 |

In the open world the camera adds no false obstacles, and the run matches the run with LiDAR only.

In the lowwall world the robot stops about 0.3 m before the wall instead of driving into it, and then fails in a different way. The wall is 2 m long and spans about 140 degrees from the stopping point, while the camera sees only 86 degrees. Turning to an open heading takes the end of the wall out of view, the merged scan then shows the goal direction as free, and the robot turns back and scrapes along the wall.

In the house the camera removed the bookshelf failure. The robot passed the bookshelf at about 342 s, continued around the house and entered the bin room. At 577.8 s its true position was $(1.25, 1.90)$, on the goal, but its estimate had drifted about 0.4 m over 60 m of travel, so it did not stop, and the run timed out 0.74 m from the goal.

A second house run with the camera and the Gazebo window open went east instead. It followed the outside of the east wing, came along the north side, entered the bin room and reported arrival after 377 s and 41.9 m, with one collision of 0.25 s. The true position was 0.57 m from the goal. The fused estimate had drifted 0.47 m, while plain wheel odometry had drifted 17.8 m. With the camera the bin goal fails on pose drift over a long route, not on obstacles.

## TurtleBot4 Maze

Single runs from $(0, 0)$ to $(5, -7)$, a straight line of 8.6 m, with a 600 s limit.

| Strategy | End | Time s | Path m | Collisions | Final error m |
| --- | --- | --- | --- | --- | --- |
| gap | stalled | 105.2 | 10.48 | 0 | 2.29 |
| apf | stalled | 142.6 | 13.05 | 0 | 2.56 |
| bug2 | timeout | 600.2 | 70.24 | 0 | 14.60 |
| tangent, before change 3 | timeout | 600.2 | 69.58 | 0 | 9.76 |
| tangent, after change 3 | success | 217.1 | 27.11 | 0 | 0.23 |

Gap and APF drove towards the goal and stopped in the pocket at about $(4.5, -4.8)$, the local minimum the maze creates. Bug2 followed walls into the north-east part of the maze and never met the m-line again. The first Tangent Bug run passed 0.64 m from the goal at 248 s while following a wall and did not leave it. This run led to change 3 in [03_strategies.md](03_strategies.md). After the change, Tangent Bug backed out of the pocket, went west and south around the wall block and reached the goal with a 0.23 m error. Change 3 was designed after this run, so the successful run is not an independent test on a new maze.

Change 3 was also run in the trap and cluttered worlds. The trap succeeded in 33.8 s with a 0.22 m error, compared with 0.30 m before, and the cluttered world succeeded in 35.5 s with a 0.09 m error. In the maze the LiDAR mean absolute error was 0.010 to 0.012 m, because every obstacle is a box.

### House After Change 3

The bin goal was run again with change 3, once with the depth camera and once without.

| Camera | End | Time s | Path m | Collisions | Contact s | Final error m | Estimate error m |
| --- | --- | --- | --- | --- | --- | --- | --- |
| on | reached, outside limit | 509.5 | 54.87 | 6 | 5.4 | 1.35 | 1.22 |
| off | stalled | 379.4 | 33.90 | 3 | 60.5 | 8.35 | 7.01 |

Both runs went west from the corridor. Without the camera the robot stalled against the bookshelf again. With the camera it passed the bookshelf, came round the north side into the bin room and stopped where it estimated the goal to be, but its estimate had drifted 1.22 m over 55 m, and it was 1.35 m from the goal. The bin goal remains limited by the west choice from the corridor and by drift over the long route.
