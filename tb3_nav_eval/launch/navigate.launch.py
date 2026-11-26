import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tb3_nav_eval import topo_map

SCENARIOS = {
    "open": {"start": (-2.0, -2.0), "goal": (2.0, 2.0)},
    "cluttered": {"start": (-2.0, -2.0), "goal": (2.0, 2.0)},
    "trap": {"start": (-2.0, 0.0), "goal": (2.0, 0.0)},
    "office": {"start": (2.2, -1.5), "goal": (-0.6, 1.65)},
    "topo": {},
    "lowwall": {"start": (-2.0, 0.0), "goal": (2.0, 0.0)},
    "house": {"start": (-2.0, -0.5), "goal": (1.25, 1.9)},
    "maze": {"start": (0.0, 0.0), "goal": (5.0, -7.0)},
}

ARGS = {
    "mode": ("sim", "sim runs Gazebo, real expects turtlebot3_bringup on the robot"),
    "world": ("cluttered", "open, cluttered, trap, lowwall, office, topo, house or maze"),
    "gui": ("false", "open the Gazebo client"),
    "exit_on_finish": ("true", "stop everything when the run ends"),
    "patrol": ("false", "drive back and forth between start and goal for a demo"),
    "strategy": ("gap", "gap, apf, bug2 or tangent"),
    "heading_source": (
        "imu",
        "imu fuses the IMU yaw with wheel odometry, odom uses wheel odometry only",
    ),
    "max_linear": ("0.18", "maximum forward speed in m/s"),
    "safe_distance": ("0.35", "obstacle clearance in m"),
    "depth": ("false", "add a low front depth camera that sees below the LiDAR plane"),
    "start_node": ("5", "start node of the topological map, topo world only"),
    "goal_node": ("18", "goal node of the topological map, topo world only"),
    "goal_x": ("1.5", "goal x in m relative to the start pose, real mode only"),
    "goal_y": ("0.0", "goal y in m relative to the start pose, real mode only"),
    "timeout": ("240.0", "run timeout in s"),
    "rep": ("0", "repetition index"),
    "run_id": ("", "name of the run, generated when empty"),
    "results_dir": ("~/tb3_results", "output folder for runs.csv and trajectories"),
}


BUMPERS = {"base_link": "base_collision", "base_scan": "lidar_sensor_collision"}


CAMERA = (
    '<sensor name="depth_camera" type="depth_camera">'
    "<pose>0.045 0 0.12 0 0.5 0</pose><always_on>true</always_on>"
    "<update_rate>10</update_rate><topic>depth_camera</topic>"
    "<camera><horizontal_fov>1.5</horizontal_fov>"
    "<image><width>160</width><height>120</height><format>R_FLOAT32</format></image>"
    "<clip><near>0.05</near><far>4.0</far></clip></camera></sensor>"
)


def robot_model(tb3, model, depth):
    with open(os.path.join(tb3, "models", f"turtlebot3_{model}", "model.sdf")) as f:
        sdf = f.read()
    if depth:
        end = sdf.index("</link>", sdf.index('<link name="base_link">'))
        sdf = sdf[:end] + CAMERA + sdf[end:]
    for link, collision in BUMPERS.items():
        start = sdf.index(f'<link name="{link}">')
        end = sdf.index("</link>", start)
        sensor = (
            f'<sensor name="bumper_{link}" type="contact"><always_on>true</always_on>'
            f"<update_rate>20</update_rate>"
            f"<contact><collision>{collision}</collision></contact></sensor>"
        )
        sdf = sdf[:end] + sensor + sdf[end:]
    path = os.path.join("/tmp", f"turtlebot3_{model}_{'depth' if depth else 'bumper'}.sdf")
    with open(path, "w") as f:
        f.write(sdf)
    return path


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    sim = a["mode"] == "sim"
    depth = a["depth"] == "true"
    pkg = get_package_share_directory("tb3_nav_eval")
    results = os.path.expanduser(a["results_dir"])
    actions = []

    waypoints = ""
    if sim and a["world"] == "topo":
        nodes = topo_map.route(int(a["start_node"]), int(a["goal_node"]))
        pts = [topo_map.node_xy(n) for n in nodes]
        SCENARIOS["topo"] = {"start": pts[0], "goal": pts[-1]}
        waypoints = ";".join(f"{x:.3f},{y:.3f}" for x, y in pts[1:-1])
        print(f"topological route {' -> '.join(map(str, nodes))}")
    if sim:
        os.environ.setdefault("TURTLEBOT3_MODEL", "burger")
        model = os.environ["TURTLEBOT3_MODEL"]
        bumpers = [
            f"/world/{a['world']}/model/{model}/link/{link}/sensor/bumper_{link}/contact"
            for link in BUMPERS
        ]
        start = SCENARIOS[a["world"]]["start"]
        goal = SCENARIOS[a["world"]]["goal"]
        tb3 = get_package_share_directory("turtlebot3_gazebo")
        gz = os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
        )
        world = os.path.join(pkg, "worlds", a["world"] + ".sdf")
        actions += [
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH", os.path.join(tb3, "models")
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz),
                launch_arguments={
                    "gz_args": f"-r -s -v2 {world}",
                    "on_exit_shutdown": "true",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(tb3, "launch", "robot_state_publisher.launch.py")
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                output="log",
                arguments=[
                    "-name",
                    model,
                    "-file",
                    robot_model(tb3, model, depth),
                    "-x",
                    str(start[0]),
                    "-y",
                    str(start[1]),
                    "-z",
                    "0.01",
                ],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                output="log",
                arguments=[
                    "--ros-args",
                    "-p",
                    "config_file:="
                    + os.path.join(tb3, "params", f"turtlebot3_{model}_bridge.yaml"),
                ],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gt_bridge",
                arguments=[
                    f"/world/{a['world']}/dynamic_pose/info"
                    "@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
                ]
                + [
                    t + "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"
                    for t in bumpers
                ]
                + (["/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image"] if depth else []),
                output="log",
            ),
        ]
        if a["gui"] == "true":
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(gz),
                    launch_arguments={
                        "gz_args": "-g -v2 --gui-config "
                        + os.path.join(pkg, "config", "demo_gui.config")
                    }.items(),
                )
            )
            actions.append(
                TimerAction(
                    period=12.0,
                    actions=[
                        ExecuteProcess(
                            cmd=[
                                "gz",
                                "service",
                                "-s",
                                "/gui/follow",
                                "--reqtype",
                                "gz.msgs.StringMsg",
                                "--reptype",
                                "gz.msgs.Boolean",
                                "--timeout",
                                "5000",
                                "--req",
                                f'data: "{model}"',
                            ],
                            output="log",
                        )
                    ],
                )
            )
    else:
        bumpers = []
        start = (0.0, 0.0)
        goal = (float(a["goal_x"]), float(a["goal_y"]))

    run_id = a["run_id"] or (
        f"{a['mode']}_{a['world'] if sim else 'lab'}_{a['strategy']}_{a['heading_source']}"
        f"_v{a['max_linear']}_d{a['safe_distance']}{'_depth' if depth else ''}_r{a['rep']}"
    )
    common = {
        "use_sim_time": sim,
        "strategy": a["strategy"],
        "heading_source": a["heading_source"],
        "max_linear": float(a["max_linear"]),
        "safe_distance": float(a["safe_distance"]),
        "start_x": start[0],
        "start_y": start[1],
        "start_yaw": 0.0,
        "goal_x": goal[0],
        "goal_y": goal[1],
    }
    navigator = Node(
        package="tb3_nav_eval",
        executable="goal_navigator",
        parameters=[
            common,
            {
                "patrol": a["patrol"] == "true",
                "waypoints": waypoints,
                "use_depth": depth,
            },
        ],
        output="screen",
    )
    logger = Node(
        package="tb3_nav_eval",
        executable="metrics_logger",
        output="screen",
        parameters=[
            common,
            {
                "run_id": run_id,
                "world": a["world"] if sim else "lab",
                "rep": int(a["rep"]),
                "timeout": float(a["timeout"]),
                "csv_path": os.path.join(results, "runs.csv"),
                "traj_dir": os.path.join(results, "traj"),
                "gt_topic": f"/world/{a['world']}/dynamic_pose/info"
                if sim
                else "gt_pose",
                "world_sdf": world if sim else "",
                "bumper_topics": ";".join(bumpers),
            },
        ],
    )
    actions += [navigator, logger]
    if a["exit_on_finish"] == "true":
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=logger, on_exit=[EmitEvent(event=Shutdown())]
                )
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(k, default_value=v, description=d)
            for k, (v, d) in ARGS.items()
        ]
        + [OpaqueFunction(function=setup)]
    )
