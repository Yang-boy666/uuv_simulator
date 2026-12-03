#!/bin/bash
# F0-F4 消融：每个配置跑一次固定推力 + 记录 + 离线评价，结果存永久目录
source /opt/ros/humble/setup.bash
source /home/zhuchao/svin_ws/install/setup.bash
source /home/zhuchao/uuv_sim_ws/install/setup.bash

EVAL=/home/zhuchao/uuv_sim_ws/src/project3_sensors/scripts/offline_trajectory_eval.py
PROBE=/home/zhuchao/zy/洋的论文/中期论文/run_gazebo_fixed_motion_probe.py
OUT=/home/zhuchao/uuv_sim_ws/thesis_runs
mkdir -p "$OUT"

cleanup() {
  pkill -9 -f "pipeline_svin" 2>/dev/null
  pkill -9 -f "gz sim" 2>/dev/null
  pkill -9 -f "gzserver" 2>/dev/null
  pkill -9 -f "okvis_node" 2>/dev/null
  pkill -9 -f "ekf_node" 2>/dev/null
  sleep 5
}

run_config() {
  local name=$1 cfg=$2
  local dir="$OUT/$name"
  rm -rf "$dir"; mkdir -p "$dir"

  ros2 launch project3_sensors pipeline_svin.launch.py \
    gui:=true rviz:=false feature_view:=false fusion_view:=false \
    reconstruction:=false autonomy:=false visual_enhancement:=false \
    record:=true record_dir:=$dir ekf_config_file:=$cfg \
    > "/tmp/launch_$name.log" 2>&1 &
  local launch_pid=$!

  for i in $(seq 1 40); do
    ros2 topic list 2>/dev/null | grep -q "/navigation/odom" && break
    sleep 5
  done

  python3 "$PROBE" "$dir" --label run1 --thrust 0.55 \
    --target-x -7.1 --max-motion-s 24 --timeout-s 130 >/dev/null 2>&1

  kill "$launch_pid" 2>/dev/null
  cleanup

  # 质检：fusion 的 x 范围是否漂到 0（漂移判定）
  local xmax
  xmax=$(awk '!/^#/{print $2}' "$dir/fusion.tum" 2>/dev/null | sort -n | tail -1)
  echo "=== $name  fusion x 最大值=$xmax  (≈-7 为好，≈0 为漂移) ==="
  python3 "$EVAL" "$dir/truth.tum" "$dir/fusion.tum" --align se3 --max-diff 0.08 --delta 1.0 2>/dev/null | grep -E "ATE  RMSE|RPE  trans"
}

cleanup

echo "### F1 外层基线（VIO+IMU角速度）###"
run_config "f1" "ekf_f1_vio_imu.yaml"

echo "### F2 加DVL ###"
run_config "f2" "ekf_f2_vio_imu_dvl.yaml"

echo "### F3 加深度 ###"
run_config "f3" "ekf_f3_vio_imu_depth.yaml"

echo "### F4 完整融合 ###"
run_config "f4" "ekf_svin_dvl_depth.yaml"

echo "=== F0 原始VIO（复用 F4 记录的 vio_raw）==="
python3 "$EVAL" "$OUT/f4/truth.tum" "$OUT/f4/vio_raw.tum" --align se3 --max-diff 0.08 --delta 1.0 2>/dev/null | grep -E "ATE  RMSE|RPE  trans"

echo "ALL_DONE"
