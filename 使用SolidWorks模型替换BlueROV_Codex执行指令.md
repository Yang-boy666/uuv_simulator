# Codex 执行任务：用 SolidWorks 机器人模型替换当前 BlueROV 仿真模型

> 使用方法：把本文件和 ROS 2 工作区放在同一台电脑上，并确保 SolidWorks 装配体或其导出文件可访问。然后对 Codex 说：  
> **“请完整读取并执行 `使用SolidWorks模型替换BlueROV_Codex执行指令.md`，不要只给建议，要实际修改、构建并验证。”**

## 1. 任务目标

请在当前电脑上完成以下工作，而不是只输出教程：

1. 自动定位 SolidWorks 机器人装配体及当前 ROS 2/Gazebo 工作区。
2. 从 CAD 模型提取或可靠计算 URDF 所需的尺寸、质量、质心、惯量、零件相对位姿和推进器安装方向。
3. 导出适合 Gazebo 使用的可视网格和简化碰撞几何。
4. 创建一个独立的机器人描述包，并生成参数化 Xacro/URDF。
5. 保留当前 BlueROV 仿真依赖的关节名、TF、推进器编号、传感器话题和 Gazebo 插件接口。
6. 根据新推进器的位置和方向重新计算推力分配矩阵。
7. 给现有启动文件增加 `legacy`/`cad` 模型选择；验证通过后让 `cad` 成为默认值，但保留旧模型作为可回退选项。
8. 完成静态检查、ROS 构建、Gazebo 无界面启动、传感器检查和推进器运动检查。

最终效果是：现有管道场景、控制器、双目相机、DVL、IMU 和推进器命令无需改变上层接口，就能使用 SolidWorks 绘制的机器人模型运行。

## 2. 工作原则

- 先检查本机文件、软件版本和现有实现，再决定修改方式。
- 必须实际创建或修改文件、执行构建和测试，并报告证据。
- 不要删除、覆盖或重命名原始 SolidWorks 文件。
- 不要直接破坏原有 `bluerov2_description`；新建描述包并保留旧模型回退入口。
- 不得凭感觉填写质量、质心、惯量、单位、推进器方向或网格缩放。
- 不得把毫米网格误当成米。机器人包围盒超过约 2 m 或小于约 0.05 m 时必须停止并核对单位。
- 不要把高面数整机 STL 直接作为唯一碰撞体。
- 不要因为视觉模型看起来正确，就宣称动力学已经正确。
- 保留工作区内与本任务无关的已有修改。
- 只有遇到无法自动确定且会实质改变结果的输入时才询问我；一次只问最关键的问题。

## 3. 自动发现输入

首先执行只读检查并记录结果：

1. 定位包含下列文件的 ROS 2 工作区根目录：
   - `src/project3_gazebo/urdf/pipeline_bluerov2.xacro`
   - `src/project3_gazebo/launch/upload_pipeline_uuv.launch.py`
   - `src/project3_control/config/pipeline_control.yaml`
   - `src/bluerov2/bluerov2_description/urdf/bluerov2.xacro`
2. 搜索当前工作目录、桌面、文档目录和我指定的 CAD 目录中的：
   - `*.SLDASM`、`*.SLDPRT`
   - `*.STEP`、`*.STP`、`*.x_t`、`*.x_b`
   - 已有的 `*.URDF`、`*.XACRO`、`*.STL`、`*.DAE`、`*.OBJ`
   - SolidWorks 质量属性报告、材料表、BOM、CSV、TXT 或截图。
3. 检查操作系统、ROS 2 版本、Gazebo/Ignition 版本，以及 `xacro`、`check_urdf`、`colcon`、`ros2`、`ign`/`gz` 是否可用。
4. 如果本机是 Windows 且安装了 SolidWorks，优先检查能否通过 SolidWorks API 或已安装的 URDF Exporter 只读打开装配体并导出数据。
5. 如果本机不能自动读取 `.SLDASM/.SLDPRT`，检查是否已有 STEP/Parasolid 和质量属性报告。仅当这些也没有时，再要求我完成一次最小人工操作：
   - 在 SolidWorks 中把总装配导出为 STEP 或 Parasolid；
   - 为整机以及每个真正运动的部件导出质量、质心、关于质心的惯量张量；
   - 明确导出单位；
   - 标出机体前、左、上方向和六个推进器的推力正方向。

如果发现多个装配体，先通过文件名、更新时间、装配体截图和尺寸判断目标；仍无法确定时再问我选择哪一个。

## 4. 当前仿真必须兼容的接口

当前工程是 ROS 2 Humble + Gazebo Fortress/Ignition 风格。替换模型时必须保留以下外部接口，除非同步修改所有使用方并通过回归测试。

### 4.1 坐标约定

- 采用 ROS REP-103 机体系：`+X` 向前、`+Y` 向左、`+Z` 向上。
- `base_link` 是整车参考坐标系。
- SolidWorks 装配坐标与该约定不一致时，不要旋转每个零件硬凑；应建立一个明确的 `cad_link` 或网格原点变换，用固定关节/`visual origin` 完成一次统一转换。
- 相机光学坐标系必须保持 ROS 光学约定。

### 4.2 必须保留的名称

- 根链接：`${ns}/base_link`
- 推进器链接：`${ns}/thruster1` 至 `${ns}/thruster6`
- 推进器关节：`thruster1` 至 `thruster6`
- 相机倾转关节：`tilt`
- 左相机链接：`${ns}/camera`、`${ns}/camera_optical`
- 右相机链接：`${ns}/camera_right`、`${ns}/camera_right_optical`
- IMU：`${ns}/imu`、`${ns}/svin_imu`
- 声呐：`${ns}/sonar`
- DVL 四束：`${ns}/dvl_beam1` 至 `${ns}/dvl_beam4`

命名空间必须继续通过 Xacro 参数 `${ns}` 控制，不能硬编码成某一个机器人名。启动系统可能使用 `bluerov2` 或 `pipeline_uuv`。

### 4.3 必须保留的 Gazebo/ROS 话题

- Gazebo 推进器输入：`${ns}/thruster1/cmd` 至 `${ns}/thruster6/cmd`
- 左目 Gazebo 图像：`${ns}/image`
- 右目 Gazebo 图像：`${ns}/image_right`
- SVIn IMU：`${ns}/svin_imu`
- DVL：`${ns}/dvl/beam1` 至 `${ns}/dvl/beam4`
- 声呐：`${ns}/sonar` 和 `${ns}/sonar/points`
- ROS 侧桥接后必须继续得到：
  - `/camera/left/image_raw`
  - `/camera/right/image_raw`
  - `/imu/data_raw`
  - `/dvl/beam1` 至 `/dvl/beam4`
  - 命名空间内的 `cmd_thruster1` 至 `cmd_thruster6`

### 4.4 当前推进器接口快照

下列数据是当前模型的兼容基线，不代表必须覆盖 CAD 实测值。若 CAD 中推进器位置或方向不同，应使用 CAD 值，并同步重算分配矩阵。

| 编号 | 当前关节位置 xyz / m | 当前 rpy / rad | 当前 joint axis |
|---|---|---|---|
| 1 | `0.1355 -0.1000 -0.0725` | `0 0 +0.7853981634` | `+1 0 0` |
| 2 | `0.1355 +0.1000 -0.0725` | `0 0 -0.7853981634` | `+1 0 0` |
| 3 | `-0.1475 -0.1000 -0.0725` | `0 0 +2.3561944902` | `-1 0 0` |
| 4 | `-0.1475 +0.1000 -0.0725` | `0 0 -2.3561944902` | `-1 0 0` |
| 5 | `0.0025 -0.1105 -0.0050` | `0 -1.5707963268 0` | `+1 0 0` |
| 6 | `0.0025 +0.1105 -0.0050` | `0 -1.5707963268 0` | `-1 0 0` |

当前推进器插件参数：

- 水密度：`1000 kg/m³`
- 推力系数：`0.011`
- 螺旋桨直径：`0.10 m`
- 命令范围：`[-40, +40]`
- `velocity_control=true`
- `use_angvel_cmd=false`

除非 CAD/推进器规格中有可靠的新数据，否则先保留这些插件参数。

### 4.5 当前传感器安装基线

若 SolidWorks 中没有准确的传感器安装基准，则先保持这些变换，以保证感知与控制回归一致：

- 左相机倾转中心：相对 `base_link` 为 `xyz="0.27 0 0"`，绕 `+Y` 倾转。
- 右相机：相对左相机 `xyz="0 -0.12 0"`，即双目基线 `0.12 m`。
- SVIn IMU：`xyz="0.058 -0.021 0.018" rpy="0 0 0"`。
- 声呐：`xyz="0.135 -0.108 0.118"`。
- DVL 发射头：`xyz="0 0 -0.22"`；四束相对向下方向倾斜 30°，偏航角分别为 `45°、135°、-135°、-45°`。

如果使用 CAD 中的新相机/IMU/DVL安装位姿，必须同步更新所有相关标定和配置，并在最终报告中列出旧值、新值和依据。不能只改 URDF 而不改标定。

### 4.6 当前物理基线

用于回归比较的现有值如下：

- 主体质量：`14.8 kg`
- 六个推进器质量：每个 `0.07 kg`，当前总质量约 `15.22 kg`
- 主体惯量：
  - `ixx=5.2539`
  - `ixy=0.0144`
  - `ixz=0.3341`
  - `iyy=7.9420`
  - `iyz=0.026`
  - `izz=6.9123`
- 当前等效浮力碰撞箱约为 `0.4647 × 0.2904 × 0.1162 m`
- 当前碰撞箱中心/近似浮心 z 约为 `-0.0290 m`
- 当前主体质心 z 约为 `-0.1162 m`
- 当前净正浮力约 `+4.52 N`

CAD 有可靠质量属性时，应替换质量和惯量，不要照抄当前明显偏保守的惯量。为了不突然改变深度控制行为，初次替换时可把净浮力目标保持在约 `+4.5 N`，之后再根据真实机器人数据调整。

## 5. CAD 数据提取要求

### 5.1 先建立参数来源表

创建 `cad_model_parameters.yaml` 和 `CAD_PARAMETER_SOURCES.md`，每个参数都要记录：

- 数值和单位；
- 来源文件/零件/配置；
- SolidWorks 配置名称；
- 获取方式（API、质量属性报告、几何计算或沿用旧值）；
- 是否为临时值；
- 最后核对日期。

至少包含：整机尺寸、各链接质量、质心、惯量张量、网格缩放、推进器中心和推力轴、传感器安装位姿、排水体积、浮心、流体密度、推进器参数、水动力参数。

### 5.2 质量、质心和惯量

- 优先直接读取 SolidWorks 在指定装配配置和材料下的质量属性。
- 所有质量必须转换为 `kg`，长度转换为 `m`，惯量转换为 `kg·m²`。
- 如果报告为 `kg·mm²`，乘 `1e-6` 转成 `kg·m²`；如果是 `g·mm²`，乘 `1e-9`。
- URDF 的惯量必须是关于该链接质心的惯量，而不是装配原点的惯量；必要时使用平行轴定理转换。
- 明确 SolidWorks “惯性积”和 URDF 非对角项的符号约定，必须根据本机 API/报告定义验证，不能猜测正负号。
- 验证惯量矩阵对称、正定，并满足刚体惯量三角关系。若不满足，停止并查明单位、参考点或符号错误。
- 固定不动的小零件可合并到 `base_link` 的质量属性中；只有真正运动的机构才应成为独立动力学链接。

### 5.3 坐标和网格

- 为整车建立一个明确的 CAD 基准坐标：前、左、上分别对应 ROS `+X/+Y/+Z`。
- 记录 CAD 原点到 `base_link` 的齐次变换。
- 优先把导出网格统一转换成米并使用 `scale="1 1 1"`；若保留毫米网格，必须显式使用 `scale="0.001 0.001 0.001"` 并通过包围盒自动检查。
- 可视网格可以保留较高细节，但应控制面数和纹理大小，避免 Gazebo 启动缓慢。
- 可视网格优先使用 DAE；如果工具链只能稳定导出 STL，可先用 STL 和 URDF 材质颜色，不要为了格式转换改变尺度或坐标。
- 每次格式转换后比较包围盒、轴向和原点，生成检查记录。

### 5.4 碰撞几何和排水体积

- 碰撞体使用非重叠的盒体、圆柱、球体或低面数凸包组合。
- 不要使用带孔、开口或数十万三角面的整机网格作为动态碰撞体。
- Gazebo 当前世界中的浮力系统根据碰撞体积产生浮力，因此重叠碰撞体会重复计算浮力；必须检查并避免体积重叠造成的虚假浮力。
- 机器人外轮廓碰撞和真实排水体积不一定相同。先检查本机 Gazebo 浮力插件是否支持独立指定浮力体；若支持，分离障碍碰撞体与浮力体；若不支持，应使用不重叠的近似体，并在报告中明确该折中。
- 浮心是排水体积的几何中心，不等于质量中心。不得直接把 SolidWorks 质心当作浮心。
- 若没有真实排水体积数据，初次仿真目标可设为：

  `rho * displaced_volume * g - total_mass * g ≈ +4.5 N`

  其中 `rho=1000 kg/m³`、`g=9.81 m/s²`。把该值标记为“继承当前仿真的临时标定值”。

### 5.5 无法从 CAD 自动得到的参数

下列参数不能仅凭 SolidWorks 外形准确得到，不允许伪造：

- 水动力附加质量；
- 线性和二次阻尼；
- 推进器推力曲线和电机动态；
- 实际排水体积和浮心（除非有封闭排水几何）；
- 线缆、泡沫、压载块和进水造成的真实水下质量分布。

第一版先继承当前 `hydrodynamics.xacro` 的参数，并在 `CAD_PARAMETER_SOURCES.md` 中标为“沿用旧模型、待 CFD/水池试验标定”。推进器插件参数同理，除非提供了可靠规格或试验数据。

## 6. 要创建的 ROS 包和文件

新建独立包，建议命名为 `cad_bluerov_description`；若工作区已有更合适命名，可采用现有规范。建议结构：

```text
src/cad_bluerov_description/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── cad_model_parameters.yaml
├── docs/
│   ├── CAD_PARAMETER_SOURCES.md
│   └── cad_vs_legacy_report.md
├── meshes/
│   ├── visual/
│   └── collision/
├── scripts/
│   ├── derive_thruster_allocation.py
│   └── validate_cad_urdf.py
└── urdf/
    ├── cad_bluerov.xacro
    ├── base.xacro
    ├── thrusters.xacro
    └── hydrodynamics.xacro
```

具体文件拆分可根据工程风格调整，但必须满足：

- `CMakeLists.txt` 安装 `urdf`、`meshes`、`config` 和必要脚本。
- `package.xml` 声明 `xacro`、`robot_state_publisher`、Gazebo 桥接及所复用描述包依赖。
- 所有网格使用 `package://cad_bluerov_description/...` URI，不使用某台电脑的绝对路径。
- `cad_bluerov.xacro` 支持至少三个参数：`namespace`、`simulation`、`density`。
- Xacro 展开后只存在一个根链接，并且所有非固定动态链接都具有合法质量和惯量。
- 只为真实运动部件建立活动关节；大量固定紧固件应合并为可视网格或固定结构，避免产生数百个无意义链接。

## 7. 推进器与控制分配矩阵

不能在移动推进器后继续沿用旧矩阵。创建脚本从最终 URDF/Xacro 或参数 YAML 自动计算：

1. 对第 `i` 个推进器取得相对 `base_link` 的位置向量 `r_i`，单位为米。
2. 取得正命令对应的单位推力方向 `d_i`，必须考虑 joint RPY、axis 正负和插件命令符号。
3. 每一列按下式计算：

   `B_i = [d_i.x, d_i.y, d_i.z, (r_i × d_i).x, (r_i × d_i).y, (r_i × d_i).z]^T`

4. 生成行主序的 6×6 `allocation_matrix`，更新：

   `src/project3_control/config/pipeline_control.yaml`

5. 输出人类可读表格，列出每个推进器的 `r_i`、`d_i`、力矩臂和命令正方向。
6. 当前六推进器布局的矩阵秩为 `5`。新模型的秩不得无意下降；如果 CAD 布局本身导致秩变化，要明确报告可控自由度，而不是篡改矩阵凑满秩。
7. 对纯 surge、sway、heave 和 yaw 指令做符号单元测试，确保机器人运动方向符合 ROS 坐标约定。

## 8. 接入现有仿真

不要直接删除旧入口。采用以下兼容方式：

1. 为新模型创建 `project3_gazebo/urdf/pipeline_cad_bluerov.xacro`，或等效的包装 Xacro。
2. 复用现有项目专用传感器配置：右目相机、四束 DVL、200 Hz SVIn IMU，以及现有桥接话题。
3. 给 `pipeline_pool.launch.py` 和 `upload_pipeline_uuv.launch.py` 增加模型选择参数，例如：

   `vehicle_model:=legacy|cad`

4. 在所有验证通过前默认使用 `legacy`；验证通过后把默认改为 `cad`，但 `legacy` 必须仍可启动。
5. 不改变上层控制器、感知节点和桥接话题能正常运行所需的外部名称。
6. 如果新模型传感器安装位姿与旧模型不同，同时更新依赖这些外参的配置，并写入对照报告。

## 9. 必须执行的静态验证

根据实际路径调整命令，但至少执行等价检查：

```bash
source /opt/ros/humble/setup.bash
cd <工作区根目录>

xacro src/project3_gazebo/urdf/pipeline_cad_bluerov.xacro \
  namespace:=pipeline_uuv simulation:=true \
  > /tmp/pipeline_cad_bluerov.urdf

check_urdf /tmp/pipeline_cad_bluerov.urdf
ign sdf -p /tmp/pipeline_cad_bluerov.urdf > /tmp/pipeline_cad_bluerov.sdf
```

另外编写并运行自动检查脚本，至少检查：

- 所有 `package://` 网格均存在；
- 网格包围盒和单位合理；
- 没有零质量或非法惯量的动态链接；
- 惯量矩阵正定；
- 不存在孤立链接和重复关节名；
- `base_link`、六个推进器、相机、DVL、IMU 和声呐链接均存在；
- 推进器编号、话题和插件数量均为 6；
- 相机基线和光学坐标方向正确；
- 最低点、最高点和宽度满足内径 `1.2 m` 管道内的安全间隙要求；
- 分配矩阵与 URDF 推进器位姿一致。

## 10. 构建和运行验证

### 10.1 构建

```bash
cd <工作区根目录>
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select cad_bluerov_description project3_gazebo project3_control
source install/setup.bash
```

修复所有由本任务引入的错误。不要用忽略错误或删除测试的方式通过构建。

### 10.2 Headless 启动

```bash
ros2 launch project3_gazebo pipeline_pool.launch.py \
  gui:=false namespace:=pipeline_uuv vehicle_model:=cad
```

用有超时的后台会话运行，收集日志，然后检查：

- 模型成功生成，没有 mesh URI、惯量、关节或插件错误；
- 模型没有爆炸、翻转、穿模、NaN 或高速自旋；
- `/camera/left/image_raw` 和 `/camera/right/image_raw` 有非空、非恒定图像；
- `/imu/data_raw` 频率接近 200 Hz；
- 四个 DVL beam 话题存在并能在有效距离内测距；
- 六个推进器命令话题全部存在；
- `robot_state_publisher` 的 TF 树连通；
- `base_link` 的朝向与前/左/上约定一致。

### 10.3 浮力和动力学冒烟测试

1. 推进器保持零命令，记录至少 20 s 的深度、姿态和速度。
2. 检查净浮力方向和数量级是否与目标约 `+4.5 N` 一致；不得出现因网格单位或碰撞体积错误造成的急速上浮/下沉。
3. 使用小推力执行 surge、sway、heave、yaw，每次 1–2 s，并在测试结束发送多次零命令。
4. 检查六个推进器正命令实际产生的方向，与自动生成的分配矩阵一致。
5. 至少执行一次现有自主控制启动，确认没有因链接名、话题或矩阵变化导致节点失效。

### 10.4 可视检查

如果 GUI 可用，保存以下截图到新包的 `docs/validation/`：

- 新机器人整体外观；
- 碰撞体显示；
- TF/关节坐标轴；
- 六个推进器编号与方向；
- 双目相机视场；
- 机器人位于 1.2 m 管道内部的间隙。

## 11. 验收标准

只有同时满足以下条件才能宣布完成：

- 新模型来自指定 SolidWorks 装配体或明确的中间格式，不是手工猜测外形。
- 单位、轴向、质量、质心和惯量均有可追溯来源。
- Xacro、URDF 和 SDF 静态检查通过。
- 新 ROS 包构建通过。
- Gazebo headless 启动通过，至少稳定运行 30 s。
- 旧模型仍能通过 `vehicle_model:=legacy` 启动。
- 新模型通过 `vehicle_model:=cad` 启动，并在验证后成为默认模型。
- 六推进器插件、左右相机、DVL、IMU、声呐和原有 ROS 桥接接口可用。
- 推力分配矩阵由新几何自动生成并通过方向测试。
- 没有绝对文件路径写入包内 URDF/Xacro。
- `README.md` 写明如何重新导出 CAD、重新生成参数、构建、启动和回退。
- 所有临时沿用值都明确标注，不能把未标定水动力参数描述为 CAD 精确值。

## 12. 最终交付报告格式

任务完成后，请给我一份简洁但有证据的报告，包含：

1. 找到并使用的 CAD 文件及 SolidWorks 配置名称。
2. 新增和修改的文件列表。
3. 整机尺寸、总质量、质心、浮心、排水体积和惯量矩阵。
4. 六个推进器的位置、方向及新分配矩阵。
5. 传感器外参是否改变。
6. 哪些参数来自 CAD，哪些沿用旧模型，哪些仍需试验标定。
7. 静态检查、构建、Gazebo 运行和话题测试结果。
8. 新模型启动命令和旧模型回退命令。
9. 验证截图和日志路径。
10. 尚未解决的风险；若无则明确写“无已知阻塞项”。

不要只告诉我“应该怎么做”。请在安全保留旧模型的前提下，把可自动完成的步骤全部完成，并以实际文件、命令输出和运行结果作为交付依据。
