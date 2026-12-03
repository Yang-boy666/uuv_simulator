# UUV 水下视觉退化与导航实验

这套补充实验使用现有 Gazebo UUV、双目相机、IMU 和 SVIn/OKVIS，研究图像增强是否改善视觉惯性定位。原工程的默认启动方式保留；本目录提供独立场景、可靠采集、五方法对照、在线前端和离线评价。

## 启动在线仿真

```bash
cd /home/zhuchao/uuv_sim_ws/research/visual_navigation
bash run.sh live profile:=low_light method:=adaptive gui:=true
```

`profile` 可选 `normal`、`low_light`、`weak_texture`、`combined`、`low_light_severe`、`combined_severe`。`method` 可选 `raw`、`clahe`、`gamma_clahe`、`mobileie`、`adaptive`。

启动后，原图位于 `/camera/left/image_raw`，处理后图像位于 `/camera/left/image_enhanced`，对应右目同名替换 `left` 为 `right`。需要图像窗口时，可在相同 ROS_DOMAIN_ID 下运行 `rqt_image_view`。本入口默认域为 101，用来避开原工程的域 0。

默认 `enabled:=false`。`enabled:=true` 可接入原工程自主控制接口；这不代表本文新增实验已经验证完整管道自主任务。精度实验使用可复现受控运动采集，见下面的流程。

## 五种方法

| 名称 | 处理 |
|---|---|
| raw | 原始 RGB 图像 |
| clahe | Lab 亮度通道 CLAHE，clipLimit=2、8×8 分块 |
| gamma_clahe | 双目共同亮度统计确定 Gamma，然后 CLAHE |
| mobileie | 现有 UIEB slim 权重，双目成批推理；固定增强基线无门控 |
| adaptive | 原图、CLAHE、Gamma-CLAHE、MobileIE 四候选之间选择，同一对左右图像选择同一分支 |

自适应策略每 3 对图像评估一次；使用 320×200 缩略图上的 BRISK 匹配、极线约束、4×3 网格覆盖和过曝比例。分数相对改善超过 15% 且绝对超过 2，连续两次满足才切换。分数仅用于候选选择，不能当作 SVIn 内部匹配内点数量。算法不读取真值、轨迹误差或测试场景名称。

在线节点保留左右原始时间戳和 frame_id，严格按相同时间戳成对处理。待处理队列有上限，过载时记录丢弃对数，避免积累无限延迟。采集采用可靠相机订阅，图像消息使用字节数组构造，避免 Python 逐字节检查造成额外延迟。

## 复现实验

下面路径是新实验目录示例，程序拒绝覆盖已有数据；重复实验请更换目录。

```bash
bash run.sh capture --output results/my_capture --profiles normal low_light weak_texture combined --duration 45 --seed 9
bash run.sh prepare results/my_capture/normal_seed9 results/my_capture/low_light_seed9 results/my_capture/weak_texture_seed9 results/my_capture/combined_seed9
bash run.sh benchmark --datasets results/my_capture/normal_seed9 results/my_capture/low_light_seed9 results/my_capture/weak_texture_seed9 results/my_capture/combined_seed9 --output results/my_accuracy --methods raw clahe gamma_clahe mobileie adaptive --rate 0.4 --domain 93
bash run.sh evaluate results/my_accuracy
bash run.sh test
```

`--rate 0.4` 是回放的墙钟速度；图像/IMU 原始时间戳及运动速度不变。它用于降低估计器计算拥塞对算法比较的影响，不能写成端到端实时导航实验。速率 1.0 的运行单独用于吞吐与掉帧分析。不同并行回放必须显式使用不同 `--domain`。

`--seed` 控制现有 DVL/深度传感器模型的随机数；Gazebo Fortress CLI 不支持 `--seed`，因此不声称已固定整个物理引擎及 IMU 的全部随机性。方法之间的严格相同输入由同一 rosbag 及 SHA256 保证。

## 评价与科研边界

- 所有方法使用同一组完整双目图像对、同一 IMU、同一配置；SVIn 内部直方图处理明确设为 NONE，避免重复 CLAHE。
- 真值只用于采集时的受控运动装置和离线评价。回放程序不向估计器发布真值。实验不是以估计位姿闭环完成任务的证明。
- 评价对象是 `/okvis_odometry` 的视觉惯性估计。DVL/深度输入已记录，但当前精度对照没有运行外层 EKF，不能将表中数据称为四源融合结果。在线启动入口接入已有融合链，不以“能启动”替代其精度验证。
- 真值由 UUV base_link 转到 IMU 原点（杆臂 58、−21、18 mm）。仅用第一个有效位姿做 SE(3) 初始对齐，不做尺度拟合或全轨迹最优对齐。
- 报告完整记录区间的 ATE、1 秒 RPE、姿态误差、初始化时间、输出数量和有效时间覆盖率；超过 0.3 秒的输出空隙不插值补成成功。无轨迹结果保留为失败，误差留空。
- 45 秒约 3 米直管段是短程验证；照明比例是渲染参数而非实测照度。当前模型未充分模拟相机读出噪声、动态浑浊、水下折射和运动模糊，不把毫米级仿真误差推及实际 UUV。
- `results/datasets_v1` 和 `benchmark_v1` 是开发检查，包含旧采集丢帧与旧版选择策略。`prepared_superseded_period1` 也不用于最终策略的证据。正式结果应核对各自 `manifest.json` 中的源码与输入哈希。

## 文件对应

`worlds/manifest.json` 给出场景外观与物理摘要。每份数据有 `capture.json`、原始 bag、增强图像缓存、前端逐帧 CSV 和源码快照。每次回放有独立 SVIn 配置、进程状态、轨迹、健康状态、回放审计和日志。`evaluate.py` 生成汇总 CSV/JSON、完整误差曲线和 PNG/PDF 图。

采用的公开组件应在论文中注明来源：[MobileIE 论文](https://arxiv.org/abs/2507.01838)、[OpenCV CLAHE 文档](https://docs.opencv.org/4.x/d6/dc7/group__imgproc__hist.html)、[OKVIS 官方代码](https://github.com/ethz-asl/okvis)。这里实现的是面向 UUV 的成对处理与选择策略，不是重新提出 MobileIE 网络或视觉惯性优化器。
