# 仿真补充实验协议（F0–F4 消融 + 记录 + 离线评价）

本文件对应《UUV导航模块_仿真补充任务与论文完整度目标》中 M0/M1 的基础设施，
描述如何用同一输入跑五种融合配置并离线复算。**本文件是操作说明，不代表实验已完成。**

## 一、五种融合配置

| 配置 | 含义 | EKF 输入 | 配置/入口 |
|---|---|---|---|
| F0 | 原始 VIO | 无外层 EKF | 直接评价 `/okvis_odometry` 或 `/svin/aligned_odom` |
| F1 | 外层基线 | VIO 位姿 + IMU 角速度 | `ekf_f1_vio_imu.yaml` |
| F2 | 加 DVL | F1 + DVL 速度 | `ekf_f2_vio_imu_dvl.yaml` |
| F3 | 加深度 | F1 + 压力深度 z | `ekf_f3_vio_imu_depth.yaml` |
| F4 | 完整融合 | F1 + DVL + 深度 | `ekf_svin_dvl_depth.yaml`（原配置） |

## 二、如何运行

```bash
cd ~/uuv_sim_ws && source install/setup.bash

# 完整仿真入口（含 Gazebo 场景）里，导航部分的融合配置由 ekf_config_file 决定：
ros2 launch project3_sensors pipeline_svin.launch.py \
  ekf_config_file:=ekf_f2_vio_imu_dvl.yaml   # 例：F2

# 开启记录（把四层轨迹写入 record_dir）：
ros2 launch project3_sensors svin_navigation.launch.py \
  record:=true record_dir:=/tmp/thesis_runs/f2_run1 \
  ekf_config_file:=ekf_f2_vio_imu_dvl.yaml
```

F0 不使用 EKF，只需保存 `/okvis_odometry`（记录器已保存为 `vio_raw.tum`）与
`/svin/aligned_odom`（`vio_adapted.tum`），离线直接评价即可。

## 三、离线评价

```bash
python3 ~/uuv_sim_ws/src/project3_sensors/scripts/offline_trajectory_eval.py \
  /tmp/thesis_runs/f2_run1/truth.tum \
  /tmp/thesis_runs/f2_run1/fusion.tum \
  --align se3 --max-diff 0.08 --delta 1.0
```

输出：ATE RMSE/均值/中位数/P95/最大值、XYZ 分量误差、RPE 平移 RMSE、关联点数与覆盖率。

## 四、记录器保存的文件

`trajectory_recorder.py` 在 `record_dir` 下写入：

- `truth.tum` — `/ground_truth/odom`
- `vio_raw.tum` — `/okvis_odometry`（原始 VIO）
- `vio_adapted.tum` — `/svin/aligned_odom`（原点适配后的 VIO）
- `fusion.tum` — `/navigation/odom`（外层 EKF 融合输出）

## 五、注意（来自计划文档的边界）

- F0→F1 观察外层滤波与额外角速度输入的整体影响；F1→F2/F3 分离辅助观测作用；
  F2/F3→F4 检查互补。不能把 F0→F4 的全部差异都归因于 DVL 或深度。
- `svin_odom_adapter` 默认用 `/navigation/dead_reckoning`（含 DVL/深度）做视觉筛选参考。
  纯观测消融时需停用该依赖分支，避免只在 EKF 关闭 DVL/深度却仍有间接输入。
- 3.49% 的绝对量约 0.77 mm 且每组仅一次，只能作为下一步实验动机，不能预设为可复现收益。
