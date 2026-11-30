from datetime import datetime
import fcntl
import os
import yaml
import launch
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

_MAPPING_LOCK_FILE = None


def acquire_single_instance_lock(lock_path: str) -> None:
    global _MAPPING_LOCK_FILE
    fh = open(lock_path, "w")
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        fh.close()
        raise RuntimeError(
            f"mapping.launch.py is already running (lock held: {lock_path}). "
            "Stop the existing session first (e.g. `pkill -USR1 -f auto_save_timer.py`)."
        ) from exc
    fh.write(f"{os.getpid()}\n")
    fh.flush()
    _MAPPING_LOCK_FILE = fh


def resolve_session_tag(map_name: str) -> str:
    return map_name or f"map_{datetime.now().strftime('%Y%m%d_%H%M%S')}"


def resolve_default_save_dir(tag: str) -> str:
    if os.path.isdir("/data"):
        return os.path.join("/data", "maps", tag)
    return os.path.join(os.getcwd(), "mapping_runs", tag)


def resolve_default_bag_dir(tag: str) -> str:
    if os.path.isdir("/data"):
        return os.path.join("/data", "bags", tag)
    return os.path.join(os.getcwd(), "mapping_runs", f"{tag}_bag")


def read_sensor_topics(lio_config_path: str, sensor: str) -> tuple[str, str]:
    default_lidar = "/livox/lidar" if sensor == "mid360" else "/iv_points"
    default_imu = "/livox/imu" if sensor == "mid360" else "/iv_imu"
    try:
        with open(lio_config_path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
        return str(cfg.get("lidar_topic", default_lidar)), str(cfg.get("imu_topic", default_imu))
    except OSError:
        return default_lidar, default_imu


def launch_nodes(context):
    acquire_single_instance_lock("/tmp/fastlio2_mapping.lock")

    sensor = LaunchConfiguration("sensor").perform(context).strip().lower()
    if sensor == "d1r":
        lio_name, pgo_name = "lio_d1r.yaml", "pgo_d1r.yaml"
    elif sensor == "mid360":
        lio_name, pgo_name = "lio_mid360.yaml", "pgo_mid360.yaml"
    else:
        raise RuntimeError(f"Unsupported sensor '{sensor}'; expected 'd1r' or 'mid360'")

    lio_cfg_override = LaunchConfiguration("lio_config").perform(context).strip()
    pgo_cfg_override = LaunchConfiguration("pgo_config").perform(context).strip()
    max_duration = float(LaunchConfiguration("max_duration").perform(context).strip())
    save_dir_override = LaunchConfiguration("save_dir").perform(context).strip()
    bag_dir_override = LaunchConfiguration("bag_dir").perform(context).strip()
    map_name = LaunchConfiguration("map_name").perform(context).strip()
    save_patches = LaunchConfiguration("save_patches").perform(context).strip().lower() in ("true", "1", "yes")
    record_bag = LaunchConfiguration("record_bag").perform(context).strip().lower() in ("true", "1", "yes")

    lio_config = lio_cfg_override or os.path.join(
        FindPackageShare("fastlio2").perform(context), "config", lio_name
    )
    pgo_config = pgo_cfg_override or os.path.join(
        FindPackageShare("pgo").perform(context), "config", pgo_name
    )
    rviz_config = PathJoinSubstitution([FindPackageShare("pgo"), "rviz", "pgo.rviz"])
    tag = resolve_session_tag(map_name)

    actions = [
        Node(
            package="fastlio2",
            namespace="fastlio2",
            executable="lio_node",
            name="lio_node",
            output="screen",
            parameters=[{"config_path": lio_config}],
        ),
        Node(
            package="pgo",
            namespace="pgo",
            executable="pgo_node",
            name="pgo_node",
            output="screen",
            parameters=[{"config_path": pgo_config}],
        ),
        Node(
            package="rviz2",
            namespace="pgo",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]

    if record_bag:
        bag_dir = bag_dir_override or resolve_default_bag_dir(tag)
        lidar_topic, imu_topic = read_sensor_topics(lio_config, sensor)
        wrapper_path = os.path.join(
            FindPackagePrefix("pgo").perform(context), "lib", "pgo", "bag_record_wrapper.py"
        )
        actions.append(
            ExecuteProcess(
                cmd=[
                    FindExecutable(name="python3"),
                    wrapper_path,
                    bag_dir,
                    lidar_topic,
                    imu_topic,
                ],
                output="screen",
                sigterm_timeout="20",
                sigkill_timeout="10",
            )
        )

    if max_duration > 0.0:
        save_dir = save_dir_override or resolve_default_save_dir(tag)
        auto_save_node = Node(
            package="pgo",
            namespace="pgo",
            executable="auto_save_timer.py",
            name="auto_save_timer",
            output="screen",
            parameters=[
                {
                    "max_duration": max_duration,
                    "save_dir": save_dir,
                    "save_patches": save_patches,
                }
            ],
        )
        actions.append(auto_save_node)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=auto_save_node,
                    on_exit=[
                        EmitEvent(
                            event=Shutdown(
                                reason="Reached max_duration and completed auto-save"
                            )
                        )
                    ],
                )
            )
        )

    return actions


def generate_launch_description():
    return launch.LaunchDescription([
        DeclareLaunchArgument("sensor", default_value="d1r", description="Sensor preset: d1r or mid360"),
        DeclareLaunchArgument("lio_config", default_value="", description="Optional path to lio.yaml override"),
        DeclareLaunchArgument("pgo_config", default_value="", description="Optional path to pgo.yaml override"),
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz2"),
        DeclareLaunchArgument(
            "record_bag",
            default_value="false",
            description="Simultaneously record raw LiDAR + IMU rosbag during mapping",
        ),
        DeclareLaunchArgument(
            "bag_dir",
            default_value="",
            description="Optional output directory override for recorded rosbag",
        ),
        DeclareLaunchArgument(
            "max_duration",
            default_value="0",
            description="Max mapping duration in seconds (e.g. 600 for 10 min); >0 auto-saves and shuts down",
        ),
        DeclareLaunchArgument(
            "map_name",
            default_value="",
            description="Optional session name shared by /data/maps/<name> and /data/bags/<name>",
        ),
        DeclareLaunchArgument(
            "save_dir",
            default_value="",
            description="Optional full directory path override for auto-save",
        ),
        DeclareLaunchArgument(
            "save_patches",
            default_value="true",
            description="Save keyframe patches and poses.txt alongside map.pcd on auto-save",
        ),
        OpaqueFunction(function=launch_nodes),
    ])
