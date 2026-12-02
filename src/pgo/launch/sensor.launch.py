"""Start LiDAR + IMU ROS 2 driver for Seyond D1-R or Livox MID-360 (single-instance protected)."""

import fcntl
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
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

    sensor = LaunchConfiguration("sensor").perform(context).strip().lower()

    if sensor == "d1r":
        cfg_override = LaunchConfiguration("d1r_config").perform(context).strip()
        d1r_config = cfg_override or os.path.join(
            FindPackageShare("pgo").perform(context),
            "config",
            "seyond_d1r.yaml",
        )
        if not os.path.isfile(d1r_config):
            raise RuntimeError(f"Seyond D1-R config file not found: {d1r_config}")
        return [
            LogInfo(
                msg=(
                    f"Starting Seyond D1-R driver (config: {d1r_config}). "
                    "Ensure LiDAR NIC has 172.168.1.x/24 IP and PTP master (ptp4l) is locked."
                )
            ),
            Node(
                package="seyond",
                executable="seyond_node",
                name="seyond",
                output="screen",
                parameters=[{"config_path": d1r_config}],
            ),
        ]

    if sensor == "mid360":
        cfg_override = LaunchConfiguration("mid360_config").perform(context).strip()
        if cfg_override:
            mid360_config = cfg_override
        else:
            mid360_config = os.path.join(
                FindPackageShare("livox_ros_driver2").perform(context),
                "config",
                "MID360_config.json",
            )
        if not os.path.isfile(mid360_config):
            raise RuntimeError(f"Livox MID-360 config file not found: {mid360_config}")

        publish_freq = float(LaunchConfiguration("publish_freq").perform(context))
        xfer_format = int(LaunchConfiguration("xfer_format").perform(context))
        frame_id = LaunchConfiguration("frame_id").perform(context).strip()

        return [
            LogInfo(msg=f"Starting Livox MID-360 driver (config: {mid360_config}, xfer_format={xfer_format})."),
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
            ),
        ]

    raise RuntimeError(f"Unsupported sensor '{sensor}'; expected 'd1r' or 'mid360'")


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sensor",
                default_value="d1r",
                description="Sensor preset: d1r or mid360",
            ),
            DeclareLaunchArgument(
                "d1r_config",
                default_value="",
                description="Optional path to Seyond D1-R driver YAML (defaults to pgo/config/seyond_d1r.yaml)",
            ),
            DeclareLaunchArgument(
                "mid360_config",
                default_value="",
                description="Optional path to MID360_config.json (defaults to livox_ros_driver2/config/MID360_config.json)",
            ),
            DeclareLaunchArgument(
                "publish_freq",
                default_value="10.0",
                description="MID-360 LiDAR publish frequency (Hz)",
            ),
            DeclareLaunchArgument(
                "xfer_format",
                default_value="1",
                description="MID-360 format: 0 = PointCloud2, 1 = Livox CustomMsg",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="livox_frame",
                description="MID-360 LiDAR frame_id",
            ),
            OpaqueFunction(function=launch_sensor),
        ]
    )
