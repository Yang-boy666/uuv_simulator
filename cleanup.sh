#!/bin/bash
# 彻底清理 UUV 仿真的所有残留进程（Gazebo Fortress 用 ign，不是 gz sim）
pkill -9 -f "pipeline_svin" 2>/dev/null
pkill -9 -f "ign" 2>/dev/null
pkill -9 -f "ros_gz" 2>/dev/null
pkill -9 -f "okvis_ros" 2>/dev/null
pkill -9 -f "project3_sensors" 2>/dev/null
pkill -9 -f "project3_control" 2>/dev/null
pkill -9 -f "project3_gazebo" 2>/dev/null
pkill -9 -f "mobileie" 2>/dev/null
pkill -9 -f "rviz2" 2>/dev/null
pkill -9 -f "gazebo_fixed_motion_probe" 2>/dev/null
sleep 3
echo "残留数: $(ps aux | grep -E 'ign|gazebo|bridge|okvis|ekf_node|rviz|mobileie|sensor_sim|project3|stereo_sync|ros2 launch' | grep -v grep | wc -l)"
