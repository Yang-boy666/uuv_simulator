"""Isolated Gazebo input capture, with no navigation estimator consuming truth."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    root = Path(__file__).resolve().parent
    gazebo = Path(get_package_share_directory("project3_gazebo"))
    sensors = Path(get_package_share_directory("project3_sensors"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world", default_value=str(root / "worlds/normal.sdf")
            ),
            DeclareLaunchArgument("seed", default_value="7"),
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("simulate_sensors", default_value="true"),
            ExecuteProcess(
                cmd=["ign", "gazebo", "-r", "-s", LaunchConfiguration("world")],
                condition=UnlessCondition(LaunchConfiguration("gui")),
                output="screen",
            ),
            ExecuteProcess(
                cmd=["ign", "gazebo", "-r", LaunchConfiguration("world")],
                condition=IfCondition(LaunchConfiguration("gui")),
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(gazebo / "launch/upload_pipeline_uuv.launch.py")
                ),
                launch_arguments={
                    "namespace": "pipeline_uuv",
                    "gazebo_world_name": "pipeline_pool",
                    "sliders": "false",
                    "publish_gt_tf": "false",
                }.items(),
            ),
            Node(
                package="project3_sensors",
                executable="sensor_simulator",
                name="sensor_simulator",
                parameters=[
                    str(sensors / "config/sensors.yaml"),
                    {
                        "random_seed": ParameterValue(
                            LaunchConfiguration("seed"), value_type=int
                        )
                    },
                ],
                condition=IfCondition(LaunchConfiguration("simulate_sensors")),
                output="screen",
            ),
        ]
    )
