"""Opt-in underwater enhancement + existing UUV navigation/control stack."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    root = Path(__file__).resolve().parent
    sensors = Path(get_package_share_directory("project3_sensors"))
    control = Path(get_package_share_directory("project3_control"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("profile", default_value="low_light"),
            DeclareLaunchArgument("method", default_value="adaptive"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("enabled", default_value="false"),
            DeclareLaunchArgument("feature_view", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(root / "capture.launch.py")),
                launch_arguments={
                    "world": PathJoinSubstitution(
                        [str(root / "worlds"), [LaunchConfiguration("profile"), ".sdf"]]
                    ),
                    "gui": LaunchConfiguration("gui"),
                    "simulate_sensors": "false",
                }.items(),
            ),
            ExecuteProcess(
                cmd=[
                    "/usr/bin/python3",
                    str(root / "paired_enhancement_node.py"),
                    "--method",
                    LaunchConfiguration("method"),
                    "--ros-args",
                    "-p",
                    "use_sim_time:=true",
                ],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(sensors / "launch/svin_navigation.launch.py")
                ),
                launch_arguments={
                    "svin_config": str(root / "svin_external.yaml"),
                    "visual_enhancement": "false",
                    "left_image_topic": "/camera/left/image_enhanced",
                    "right_image_topic": "/camera/right/image_enhanced",
                    "feature_view": LaunchConfiguration("feature_view"),
                    "fusion_view": "false",
                    "reconstruction": "false",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(control / "launch/pipeline_autonomy.launch.py")
                ),
                launch_arguments={
                    "namespace": "pipeline_uuv",
                    "enabled": LaunchConfiguration("enabled"),
                    "odom_topic": "/navigation/odom",
                    "sonar_topic": "sonar",
                    "rviz": "false",
                }.items(),
            ),
        ]
    )
