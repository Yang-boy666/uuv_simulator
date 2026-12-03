#!/usr/bin/env bash
set -eo pipefail
research_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/zhuchao/svin_ws/install/setup.bash
source /home/zhuchao/uuv_sim_ws/install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}"
export IGN_PARTITION="${IGN_PARTITION:-uuv_visual_research_${USER}_${ROS_DOMAIN_ID}}"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=2
action="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
case "$action" in
  live) ros2 launch "$research_dir/live.launch.py" "$@" ;;
  capture) python3 "$research_dir/capture_all.py" "$@" ;;
  prepare) python3 "$research_dir/prepare_images.py" "$@" ;;
  benchmark) python3 "$research_dir/benchmark.py" "$@" ;;
  evaluate) python3 "$research_dir/evaluate.py" "$@" ;;
  test) cd "$research_dir"; python3 -m unittest -v test_research.py ;;
  *) echo 'Usage: run.sh {live|capture|prepare|benchmark|evaluate|test} [arguments]'; exit 2 ;;
esac
