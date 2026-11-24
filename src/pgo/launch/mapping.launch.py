import launch
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lio_config = PathJoinSubstitution([FindPackageShare("fastlio2"), "config", "lio.yaml"])
    pgo_config = PathJoinSubstitution([FindPackageShare("pgo"), "config", "pgo.yaml"])
    rviz_config = PathJoinSubstitution([FindPackageShare("pgo"), "rviz", "pgo.rviz"])

    return launch.LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false", description="Start RViz2"),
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
    ])
