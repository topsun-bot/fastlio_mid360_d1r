"""Start Livox MID-360 LiDAR + IMU ROS 2 driver (single-instance protected)."""

import fcntl
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

_SENSOR_LOCK_FILE = None


def acquire_single_instance_lock(lock_path: str) -> None:
    global _SENSOR_LOCK_FILE
    fh = open(lock_path, "w")
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        fh.close()
        raise RuntimeError(
            f"sensor.launch.py is already running (lock held: {lock_path}). "
            "Do not start duplicate sensor drivers."
        ) from exc
    fh.write(f"{os.getpid()}\n")
    fh.flush()
    _SENSOR_LOCK_FILE = fh


def launch_sensor(context):
    acquire_single_instance_lock("/tmp/fastlio2_sensor.lock")

    cfg_override = LaunchConfiguration("mid360_config").perform(context).strip()
    if cfg_override:
        mid360_config = cfg_override
    else:
        mid360_config = os.path.join(
            FindPackageShare("livox_ros_driver2").perform(context),
            "config",
            "MID360_config.json",
        )

    publish_freq = float(LaunchConfiguration("publish_freq").perform(context))
    xfer_format = int(LaunchConfiguration("xfer_format").perform(context))
    frame_id = LaunchConfiguration("frame_id").perform(context).strip()

    return [
        Node(
            package="livox_ros_driver2",
            executable="livox_ros_driver2_node",
            name="livox_lidar_publisher",
            output="screen",
            parameters=[
                {"xfer_format": xfer_format},
                {"multi_topic": 0},
                {"data_src": 0},
                {"publish_freq": publish_freq},
                {"output_data_type": 0},
                {"frame_id": frame_id},
                {"user_config_path": mid360_config},
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mid360_config",
                default_value="",
                description="Optional path to MID360_config.json",
            ),
            DeclareLaunchArgument(
                "publish_freq",
                default_value="10.0",
                description="LiDAR publish frequency (Hz)",
            ),
            DeclareLaunchArgument(
                "xfer_format",
                default_value="1",
                description="0: PointCloud2, 1: Livox CustomMsg",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="livox_frame",
                description="LiDAR frame_id",
            ),
            OpaqueFunction(function=launch_sensor),
        ]
    )
