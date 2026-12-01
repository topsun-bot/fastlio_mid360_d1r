"""Launch FAST-LIO2 frontend + prior-map GICP localizer (supports sensor:=d1r or mid360)."""

import fcntl
import os
import launch
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

_LOCALIZATION_LOCK_FILE = None


def acquire_single_instance_lock(lock_path: str) -> None:
    global _LOCALIZATION_LOCK_FILE
    fh = open(lock_path, "w")
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        fh.close()
        raise RuntimeError(
            f"localization.launch.py is already running (lock held: {lock_path}). "
            "Stop the existing localization session first."
        ) from exc
    fh.write(f"{os.getpid()}\n")
    fh.flush()
    _LOCALIZATION_LOCK_FILE = fh


def launch_nodes(context):
    acquire_single_instance_lock("/tmp/fastlio2_localization.lock")

    sensor = LaunchConfiguration("sensor").perform(context).strip().lower()
    if sensor == "d1r":
        lio_name, loc_name = "lio_d1r.yaml", "localizer_d1r.yaml"
    elif sensor == "mid360":
        lio_name, loc_name = "lio_mid360.yaml", "localizer_mid360.yaml"
    else:
        raise RuntimeError(f"Unsupported sensor '{sensor}'; expected 'd1r' or 'mid360'")

    lio_cfg_override = LaunchConfiguration("lio_config").perform(context).strip()
    loc_cfg_override = LaunchConfiguration("localizer_config").perform(context).strip()
    map_path = LaunchConfiguration("map_path").perform(context).strip()
    auto_relocalize = LaunchConfiguration("auto_relocalize").perform(context).strip().lower() in ("true", "1", "yes")
    init_x = float(LaunchConfiguration("init_x").perform(context).strip())
    init_y = float(LaunchConfiguration("init_y").perform(context).strip())
    init_z = float(LaunchConfiguration("init_z").perform(context).strip())
    init_yaw = float(LaunchConfiguration("init_yaw").perform(context).strip())
    init_pitch = float(LaunchConfiguration("init_pitch").perform(context).strip())
    init_roll = float(LaunchConfiguration("init_roll").perform(context).strip())
    initial_z = float(LaunchConfiguration("initial_z").perform(context).strip())

    lio_config = lio_cfg_override or os.path.join(
        FindPackageShare("fastlio2").perform(context), "config", lio_name
    )
    localizer_config = loc_cfg_override or os.path.join(
        FindPackageShare("localizer").perform(context), "config", loc_name
    )
    rviz_config = PathJoinSubstitution([FindPackageShare("localizer"), "rviz", "localizer.rviz"])

    return [
        Node(
            package="fastlio2",
            namespace="fastlio2",
            executable="lio_node",
            name="lio_node",
            output="screen",
            parameters=[{"config_path": lio_config}],
        ),
        Node(
            package="localizer",
            namespace="localizer",
            executable="localizer_node",
            name="localizer_node",
            output="screen",
            parameters=[
                {
                    "config_path": localizer_config,
                    "map_path": map_path,
                    "auto_relocalize": auto_relocalize,
                    "init_x": init_x,
                    "init_y": init_y,
                    "init_z": init_z,
                    "init_yaw": init_yaw,
                    "init_pitch": init_pitch,
                    "init_roll": init_roll,
                    "initial_z": initial_z,
                }
            ],
        ),
        Node(
            package="rviz2",
            namespace="localizer",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]


def generate_launch_description():
    return launch.LaunchDescription(
        [
            DeclareLaunchArgument("sensor", default_value="d1r", description="Sensor preset: d1r or mid360"),
            DeclareLaunchArgument("map_path", default_value="", description="Optional prior map .pcd path loaded at startup"),
            DeclareLaunchArgument("lio_config", default_value="", description="Optional override path for LIO YAML"),
            DeclareLaunchArgument("localizer_config", default_value="", description="Optional override path for localizer YAML"),
            DeclareLaunchArgument("rviz", default_value="false", description="Start RViz2"),
            DeclareLaunchArgument("auto_relocalize", default_value="false", description="Automatically trigger relocalization using init_* pose after map load"),
            DeclareLaunchArgument("init_x", default_value="0.0", description="Initial X (m) for auto_relocalize"),
            DeclareLaunchArgument("init_y", default_value="0.0", description="Initial Y (m) for auto_relocalize"),
            DeclareLaunchArgument("init_z", default_value="0.0", description="Initial Z (m) for auto_relocalize"),
            DeclareLaunchArgument("init_yaw", default_value="0.0", description="Initial yaw (rad) for auto_relocalize"),
            DeclareLaunchArgument("init_pitch", default_value="0.0", description="Initial pitch (rad) for auto_relocalize"),
            DeclareLaunchArgument("init_roll", default_value="0.0", description="Initial roll (rad) for auto_relocalize"),
            DeclareLaunchArgument("initial_z", default_value="0.0", description="Default Z (m) used by RViz 2D Pose Estimate (/initialpose)"),
            OpaqueFunction(function=launch_nodes),
        ]
    )
