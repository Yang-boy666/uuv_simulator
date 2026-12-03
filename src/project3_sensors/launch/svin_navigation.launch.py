from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    enable_svin = LaunchConfiguration("enable_svin")
    feature_view = LaunchConfiguration("feature_view")
    fusion_view = LaunchConfiguration("fusion_view")
    reconstruction = LaunchConfiguration("reconstruction")
    visual_enhancement = LaunchConfiguration("visual_enhancement")
    left_image_topic = LaunchConfiguration("left_image_topic")
    right_image_topic = LaunchConfiguration("right_image_topic")
    ekf_config_file = LaunchConfiguration("ekf_config_file")
    record = LaunchConfiguration("record")
    record_dir = LaunchConfiguration("record_dir")
    sensor_config = PathJoinSubstitution(
        [FindPackageShare("project3_sensors"), "config", "sensors.yaml"]
    )
    svin_config = LaunchConfiguration("svin_config")
    ekf_config = PathJoinSubstitution(
        [FindPackageShare("project3_sensors"), "config", ekf_config_file]
    )

    stereo_sync = Node(
        package="okvis_ros",
        executable="stereo_sync",
        name="stereo_sync",
        output="screen",
        condition=IfCondition(enable_svin),
        parameters=[
            {
                "use_sim_time": True,
                "config_filename": svin_config,
                "left_img_topic": left_image_topic,
                "right_img_topic": right_image_topic,
                "compressed": False,
            }
        ],
    )
    okvis = Node(
        package="okvis_ros",
        executable="okvis_node",
        name="okvis_node",
        output="screen",
        condition=IfCondition(enable_svin),
        parameters=[
            {
                "use_sim_time": True,
                "config_filename": svin_config,
                "mesh_file": "firefly.dae",
            }
        ],
        remappings=[
            ("camera0", "/cam0/image_raw"),
            ("camera1", "/cam1/image_raw"),
            ("imu", "/imu/data_raw"),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_svin", default_value="true"),
            DeclareLaunchArgument("svin_config", default_value=PathJoinSubstitution(
                [FindPackageShare("project3_sensors"), "config", "svin_pipeline_sim.yaml"]
            )),
            DeclareLaunchArgument("feature_view", default_value="true"),
            DeclareLaunchArgument("fusion_view", default_value="true"),
            DeclareLaunchArgument("reconstruction", default_value="true"),
            DeclareLaunchArgument("visual_enhancement", default_value="false"),
            DeclareLaunchArgument("left_image_topic", default_value="/camera/left/image_raw"),
            DeclareLaunchArgument("right_image_topic", default_value="/camera/right/image_raw"),
            DeclareLaunchArgument("ekf_config_file", default_value="ekf_svin_dvl_depth.yaml"),
            DeclareLaunchArgument("record", default_value="false"),
            DeclareLaunchArgument("record_dir", default_value="/tmp/thesis_runs/default"),
            SetEnvironmentVariable("ROS_LOG_DIR", "/tmp/ros_logs_pipeline_svin"),
            ExecuteProcess(
                cmd=[
                    "/home/zhuchao/.venvs/mobileie/bin/python",
                    "/home/zhuchao/uuv_sim_ws/src/project3_sensors/scripts/mobileie_stereo_node.py",
                    "--ros-args", "-r", "__node:=mobileie_stereo",
                    "-p", "use_sim_time:=true",
                ],
                condition=IfCondition(visual_enhancement),
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="sensor_simulator",
                name="sensor_simulator",
                parameters=[sensor_config],
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="camera_info_publisher",
                name="camera_info_publisher",
                parameters=[sensor_config],
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="dead_reckoning_guard",
                name="dead_reckoning_guard",
                parameters=[sensor_config],
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="orb_stereo_visualizer",
                name="orb_stereo_visualizer",
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(enable_svin),
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="stereo_perception",
                name="stereo_perception",
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(enable_svin),
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="fusion_dashboard",
                name="fusion_dashboard",
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
            Node(
                package="project3_sensors",
                executable="stereo_pipe_reconstructor",
                name="stereo_pipe_reconstructor",
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(reconstruction),
                output="screen",
            ),
            # Let Gazebo publish clock and initial sensor samples before SVIn starts.
            TimerAction(period=2.0, actions=[stereo_sync, okvis]),
            TimerAction(
                period=4.0,
                actions=[
                    Node(
                        package="rqt_image_view",
                        executable="rqt_image_view",
                        name="orb_feature_view",
                        arguments=["/vision/orb_matches"],
                        condition=IfCondition(feature_view),
                        output="screen",
                    )
                ],
            ),
            TimerAction(
                period=4.5,
                actions=[
                    Node(
                        package="rqt_image_view",
                        executable="rqt_image_view",
                        name="fusion_navigation_view",
                        arguments=["/navigation/fusion_dashboard"],
                        condition=IfCondition(fusion_view),
                        output="screen",
                    )
                ],
            ),
            Node(
                package="project3_sensors",
                executable="svin_odom_adapter",
                name="svin_odom_adapter",
                parameters=[sensor_config],
                condition=IfCondition(enable_svin),
                output="screen",
            ),
            # Starting the EKF after SVIn avoids initializing world X/Y from a
            # depth-only sample before the first visual-inertial pose arrives.
            TimerAction(
                period=6.0,
                actions=[
                    Node(
                        package="robot_localization",
                        executable="ekf_node",
                        name="ekf_filter_node",
                        parameters=[ekf_config],
                        remappings=[("odometry/filtered", "/navigation/odom")],
                        condition=IfCondition(enable_svin),
                        output="screen",
                    )
                ],
            ),
            TimerAction(
                period=7.0,
                actions=[
                    Node(
                        package="project3_sensors",
                        executable="navigation_evaluator",
                        name="navigation_evaluator",
                        parameters=[sensor_config],
                        condition=IfCondition(enable_svin),
                        output="screen",
                    )
                ],
            ),
            # 轨迹记录器：保存真值/原始VIO/适配VIO/融合四层轨迹，供离线复算
            ExecuteProcess(
                cmd=[
                    "python3",
                    "/home/zhuchao/uuv_sim_ws/src/project3_sensors/scripts/trajectory_recorder.py",
                    "--ros-args", "-r", "__node:=trajectory_recorder",
                    "-p", "use_sim_time:=true",
                    "-p", ["output_dir:=", record_dir],
                ],
                condition=IfCondition(record),
                output="screen",
            ),
        ]
    )
