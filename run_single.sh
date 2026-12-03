#!/bin/bash
# 单配置测试：run_single.sh <名字> <ekf配置文件>
source /opt/ros/humble/setup.bash
source /home/zhuchao/svin_ws/install/setup.bash
source /home/zhuchao/uuv_sim_ws/install/setup.bash

NAME=$1
CFG=$2
EVAL=/home/zhuchao/uuv_sim_ws/src/project3_sensors/scripts/offline_trajectory_eval.py
PROBE=/home/zhuchao/zy/洋的论文/中期论文/run_gazebo_fixed_motion_probe.py
DIR=/home/zhuchao/uuv_sim_ws/thesis_runs/$NAME

# 清理残留（优雅）
pkill -f "pipeline_svin.launch" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
pkill -f "okvis_node" 2>/dev/null
sleep 5

mkdir -p "$DIR"

ros2 launch project3_sensors pipeline_svin.launch.py \
  gui:=true rviz:=false feature_view:=false fusion_view:=false \
  reconstruction:=false autonomy:=false visual_enhancement:=false \
  record:=true record_dir:=$DIR ekf_config_file:=$CFG \
  > "/tmp/launch_$NAME.log" 2>&1 &
LPID=$!

for i in $(seq 1 40); do
  ros2 topic list 2>/dev/null | grep -q "/navigation/odom" && { echo "话题就绪"; break; }
  sleep 5
done

python3 "$PROBE" "$DIR" --label run1 --thrust 0.55 \
  --target-x -7.1 --max-motion-s 24 --timeout-s 130 2>&1 | tail -3

kill -INT "$LPID" 2>/dev/null
sleep 10
pkill -f "pipeline_svin.launch" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
sleep 3

echo "=== 质检 $NAME ==="
ls -la "$DIR"/*.tum 2>&1 | awk '{print $5, $9}'
echo "--- fusion x 最大值 ---"
awk '!/^#/{print $2}' "$DIR/fusion.tum" 2>/dev/null | sort -n | tail -1
echo "--- 离线评价 ---"
python3 "$EVAL" "$DIR/truth.tum" "$DIR/fusion.tum" --align se3 --max-diff 0.08 --delta 1.0 2>/dev/null | grep -E "ATE  RMSE|RPE  trans"
echo "DONE"
