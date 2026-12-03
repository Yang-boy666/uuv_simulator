#!/usr/bin/env python3
"""Build thesis figures/video from saved observations and measured metrics."""
import argparse
import csv
import json
import sqlite3
from pathlib import Path
import cv2
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from frontend import rgb

PROFILES = [
    "normal",
    "low_light",
    "weak_texture",
    "combined",
    "low_light_severe",
    "combined_severe",
]
METHODS = ["raw", "clahe", "gamma_clahe", "mobileie", "adaptive"]
LABELS = {
    "normal": "正常",
    "low_light": "低光照",
    "weak_texture": "弱纹理",
    "combined": "低光照+弱纹理",
    "low_light_severe": "严重低光照",
    "combined_severe": "严重低光照+弱纹理",
}


def build(root):
    dest = root / "paper_artifacts"
    dest.mkdir(exist_ok=True)
    datasets = root / "datasets_v2"
    fig, axes = plt.subplots(6, 3, figsize=(12, 15))
    for i, profile in enumerate(PROFILES):
        for j, method in enumerate(["raw", "mobileie", "adaptive"]):
            image = cv2.imread(
                str(
                    datasets
                    / (profile + "_seed8")
                    / "prepared"
                    / f"frame_0150_{method}.png"
                )
            )
            axes[i, j].imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
            axes[i, j].set_axis_off()
            axes[i, j].set_title(profile + " / " + method, fontsize=9)
    fig.tight_layout()
    for ext in ["png", "pdf"]:
        fig.savefig(dest / ("underwater_image_comparison." + ext), dpi=180)
    plt.close(fig)
    rows = []
    for profile in PROFILES:
        data = list(
            csv.DictReader(
                (datasets / (profile + "_seed8") / "prepared/frontend.csv").open()
            )
        )
        for method in METHODS:
            selected = [r for r in data if r["method"] == method]
            row = {
                "profile": profile,
                "method": method,
                "pairs": len(selected),
                "mean_proxy_matches": float(
                    np.mean([float(r["stereo_matches"]) for r in selected])
                ),
                "mean_proxy_coverage_cells": float(
                    np.mean([float(r["occupied_cells"]) for r in selected])
                ),
                "mean_compute_ms": float(
                    np.mean([float(r["compute_ms"]) for r in selected[5:]])
                ),
                "p95_compute_ms": float(
                    np.percentile([float(r["compute_ms"]) for r in selected[5:]], 95)
                ),
            }
            rows.append(row)
    with (dest / "frontend_summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for ax, profile in zip(axes.ravel(), PROFILES):
        values = [r["mean_proxy_matches"] for r in rows if r["profile"] == profile]
        ax.bar(
            METHODS,
            values,
            color=["#555555", "#2588bc", "#55ad77", "#c28d43", "#c55161"],
        )
        ax.set_title(profile)
        ax.tick_params(axis="x", rotation=30)
        ax.set_ylabel("Proxy stereo matches (320 x 200)")
    fig.tight_layout()
    for ext in ["png", "pdf"]:
        fig.savefig(dest / ("frontend_geometry." + ext), dpi=180)
    plt.close(fig)
    # A genuine 10 Hz recording, not an animation synthesized from a trajectory.
    dataset = datasets / "combined_seed8"
    db = sqlite3.connect(next((dataset / "bag").glob("*.db3")))
    cache = sqlite3.connect(dataset / "prepared/images.db3")
    topic = db.execute(
        "SELECT id FROM topics WHERE name='/camera/left/image_raw'"
    ).fetchone()[0]
    writer = cv2.VideoWriter(
        str(dest / "combined_raw_vs_adaptive.mp4"),
        cv2.VideoWriter_fourcc(*"mp4v"),
        10.0,
        (1280, 450),
    )
    if not writer.isOpened():
        raise RuntimeError("MP4 encoder unavailable")
    count = 0
    for t, data in db.execute(
        "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topic,),
    ):
        processed = cache.execute(
            "SELECT png FROM images WHERE method='adaptive' AND timestamp=? AND side='left'",
            (t,),
        ).fetchone()
        if processed is None:
            continue
        original = rgb(deserialize_message(data, Image))[:, :, ::-1]
        enhanced = cv2.imdecode(np.frombuffer(processed[0], np.uint8), cv2.IMREAD_COLOR)
        canvas = np.zeros((450, 1280, 3), np.uint8)
        canvas[50:, :640] = original
        canvas[50:, 640:] = enhanced
        cv2.putText(
            canvas,
            "RAW | underwater combined degradation",
            (12, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            "STEREO ADAPTIVE | same acquisition time",
            (652, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        writer.write(canvas)
        count += 1
    writer.release()
    db.close()
    cache.close()
    (dest / "video.json").write_text(
        json.dumps(
            {
                "frames": count,
                "fps": 10,
                "source_dataset": str(dataset),
                "content": "Recorded rendered images; no synthetic trajectory or fabricated frame",
            },
            indent=2,
        )
    )
    return dest


def report(root, dest):
    accuracy = root / "benchmark_accuracy"
    metrics = json.loads((accuracy / "summary.json").read_text())
    rows = sorted(
        metrics,
        key=lambda r: (
            PROFILES.index(r["dataset"].replace("_seed8", "")),
            METHODS.index(r["method"]),
        ),
    )

    def number(value, scale=1):
        return "—" if value is None else f"{value*scale:.2f}"

    table = [
        "| 场景 | 方法 | ATE RMSE / mm | 1 s RPE / mm | 姿态 RMSE / ° | 时间覆盖率 | 输出位姿数 |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for r in rows:
        table.append(
            f"| {LABELS[r['dataset'].replace('_seed8','')]} | {r['method']} | {number(r['ate_rmse_m'],1000)} | {number(r['rpe_1s_rmse_m'],1000)} | {number(r['attitude_rmse_deg'])} | {r['coverage']:.1%} | {r['samples']} |"
        )
    comparisons = []
    for profile in PROFILES:
        pair = {r["method"]: r for r in rows if r["dataset"] == profile + "_seed8"}
        if (
            "raw" in pair
            and "adaptive" in pair
            and all(pair[m]["ate_rmse_m"] is not None for m in ["raw", "adaptive"])
        ):
            raw, adapt = pair["raw"], pair["adaptive"]
            change = 100 * (raw["ate_rmse_m"] - adapt["ate_rmse_m"]) / raw["ate_rmse_m"]
            comparisons.append(
                f"- {LABELS[profile]}：原图 {raw['ate_rmse_m']*1000:.2f} mm，自适应 {adapt['ate_rmse_m']*1000:.2f} mm，ATE {'降低' if change>=0 else '升高'} {abs(change):.1f}%；覆盖率分别为 {raw['coverage']:.1%}、{adapt['coverage']:.1%}。"
            )
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for ax, profile in zip(axes.ravel(), PROFILES):
        subset = [r for r in rows if r["dataset"] == profile + "_seed8"]
        valid = [r for r in subset if r["ate_rmse_m"] is not None]
        bars = ax.bar(
            [r["method"] for r in valid],
            [r["ate_rmse_m"] * 1000 for r in valid],
            color=["#555555" if r["method"] == "raw" else "#2588bc" for r in valid],
        )
        ax.set_title(profile)
        ax.set_ylabel("ATE RMSE (mm)")
        ax.tick_params(axis="x", rotation=30)
        if valid and max(r["ate_rmse_m"] for r in valid) > 30 * min(
            r["ate_rmse_m"] for r in valid
        ):
            ax.set_yscale("log")
            ax.set_ylabel("ATE RMSE (mm, log scale)")
        for bar, row in zip(bars, valid):
            ax.annotate(
                f"{row['coverage']:.1%}",
                (bar.get_x() + bar.get_width() / 2, bar.get_height()),
                ha="center",
                va="bottom",
                fontsize=8,
            )
    fig.suptitle("0.4x replay; labels show temporal coverage; single run per cell")
    fig.tight_layout()
    for ext in ["png", "pdf"]:
        fig.savefig(dest / ("navigation_accuracy." + ext), dpi=180)
    plt.close(fig)
    online = root / "online_smoke_v4"
    timing = list(csv.DictReader((online / "timing.csv").open()))
    latencies = np.array([float(r["processing_and_publish_ms"]) for r in timing])
    smoke = json.loads((online / "smoke.json").read_text())
    online_stats = {
        "pairs": smoke["received_pairs"],
        "input_hz": 10,
        "mean_processing_publish_ms": float(latencies.mean()),
        "p95_processing_publish_ms": float(np.percentile(latencies, 95)),
        "max_processing_publish_ms": float(latencies.max()),
    }
    (dest / "online_summary.json").write_text(json.dumps(online_stats, indent=2))
    text = f"""# UUV 水下视觉退化仿真完善与实测结果

状态：{'本批 18 项初步精度对照已完成' if len(rows)==18 else f'实验进行中，目前已汇总 {len(rows)}/18 项，结果尚未定稿'}。

采集日期：2026-11-18；整理更新：2026-11-19。研究对象：UUV 导航模块中的视觉惯性定位前端。以下数值来自本次实际 Gazebo 数据采集与 SVIn/OKVIS 回放；属于短程仿真初步结果，不是实物 UUV 精度或统计显著性结论。

## 1. 本次已完成的工作

1. 新增正常、低光照、弱纹理、组合退化及两个严重低光照场景。低光照比例分别为 0.12、0.015；弱纹理保留每四组中的一组标记并降低墙面标记对比度。场景间碰撞和物理描述的 SHA256 一致。
2. 修复图像采集丢帧：相机改用可靠传输；正式数据每种工况约 450 对双目图像、45 秒、约 3.2～3.3 m 直管段，IMU 实际约 100 Hz。配置标称 200 Hz，但世界 0.01 s 物理步长限制了实际采样率，这一点必须在论文中按实测说明。
3. 实现左右相机共同决策的增强前端，比较 raw、CLAHE、Gamma-CLAHE、固定 MobileIE 和 adaptive。保留图像原始时间戳；引入匹配几何评分、过曝惩罚与切换滞后。
4. 形成同输入回放、完整轨迹记录、初始化/覆盖率检查、CSV/JSON/PDF/PNG 输出和原始视频对照。冻结输入、权重、源码快照及 SVIn 配置，记录失败，不把缺失轨迹记为零误差。
5. 新入口已接入原 UUV 融合导航链，30 秒接口检查观察到增强双目、VIO、适配里程计和融合里程计输出。此项仅证明接口连通；本节精度表评价的是 VIO，而非外层 EKF。

## 2. 方法与评价口径

增强候选包括原图、Lab 亮度 CLAHE、双目共同 Gamma 参数加 CLAHE，以及原项目 MobileIE UIEB slim 权重。自适应分数为 `有效双目匹配数 × (0.5 + 0.5 × 网格覆盖比例) × (1 − 0.5 × 过曝比例)`。评估图像缩小至 320×200，BRISK 阈值 12、1 个 octave、最多 300 个关键点，描述子比值阈值 0.75，纵向像素差小于 1.5，视差位于 0.25～90。每 3 对图像评估一次，需相对改善超过 15% 且绝对改善超过 2、连续两次满足才切换。上述参数在本批正式缓存生成前确定；选择不读取真值或轨迹误差。

同一工况的所有方法使用同一原始 bag、同一完整双目时间戳集合、同一 IMU 和标定。内部 CLAHE 关闭，避免把外部增强和内部处理混在一起。IMU 参考点由 UUV 真值加固定杆臂换算；只以首个有效位姿作初始 SE(3) 对齐，不做尺度拟合，不对整段轨迹寻优。RPE 为 1 秒间隔的局部相对平移误差。覆盖率在固定 10 Hz 时间网格计算，跨越超过 0.3 秒缺口不算有效。

精度对照以 0.4 倍墙钟速度回放，原始时间戳不改变，用于缓解计算拥塞；不能表述为实时系统精度。另有 1.0 倍回放结果，部分增强方法出现同步缓冲丢帧，单独保存在 `benchmark_v2`，不与下表混合取最优。正常、低光照、弱纹理和组合工况重点比较原图与自适应；两个严重低光照工况补充五方法消融。

## 3. 实际结果

{chr(10).join(table)}

{chr(10).join(comparisons)}

**ATE 改善不代表所有导航指标同步改善。** 本批低光照和组合退化中，自适应方法的 ATE 下降，但 1 秒 RPE 上升；正常光照及单独弱纹理工况的 ATE 也未改善。因此目前应写“在部分退化工况中降低了本段轨迹的绝对位置误差”，不能写成“全面提高导航精度”。单独弱纹理仍是后续需要改进的问题。

这些变化是每格一次运行的观测，不能写成“稳定提升”“显著优于”或跨环境保证。SVIn 的异步线程、RANSAC 与有墙钟时间限制的优化也可能带来重复运行差异；微小毫米级差异尤其需要多次重复确认。负面结果应与正面结果一起保留。

**覆盖率只说明有连续位姿输出，不等于估计正确。** 固定 MobileIE 在严重低光照中出现明显漂移，不能因为仍有位姿消息而判为成功。汇总中的 `diverged_ate_exceeds_path_length` 表示 ATE 已超过该段真实路程，是事后质量检查标记，不能当成预先定义的任务成功率标准。图中保留大误差；必要面板明确采用对数坐标，未删掉异常结果。

## 4. 在线能力与当前限制

在线前端检查：10 Hz 输入 {smoke['sent_pairs']} 对，输出 {smoke['received_pairs']} 对；左右图像时间戳与 frame_id 均通过核查。处理加发布平均 {latencies.mean():.1f} ms，P95 {np.percentile(latencies,95):.1f} ms，最大 {latencies.max():.1f} ms。平均吞吐通过此次短测试，但部分决策帧超过 100 ms，不能声称每帧满足硬实时期限。完整导航栈在同速运行时仍可见图像同步/缓冲丢帧；本次没有修改或隐瞒这些日志。

仿真采用受控运动采集，真值只用于生成运动条件及离线评价，回放不向估计器发布真值。没有完成全管道、转弯/分支、长时间漂移或整艇自主任务成功率验证。相机读出噪声、散射、折射和动态浑浊尚未充分建模；低光照参数是渲染量，不是实测 lux。现有固定 MobileIE 模型属于公开预训练权重应用，不写为自行训练或原创网络。

## 5. 如何放入六章论文

| 章节 | 本次可补充的内容 | 不能据此替代的内容 |
|---|---|---|
| 第 1 章 | 水下退化与“图像质量不等于定位质量”的问题动机 | 不把一次仿真结论写成普遍规律 |
| 第 2 章 | 双目同步约束、增强输入输出、时间戳/参考点和分层接口 | 原有水下标定与融合模型推导 |
| 第 3 章 | 保持真实水池试验的材料边界 | 本次仿真不能充当水池实物结果 |
| 第 4 章 | 候选增强、成对选择、几何代理评分、五方法消融、适用与失效分析 | 未训练网络不写训练创新；代理特征数不冒充 VIO 内点数 |
| 第 5 章 | 六种可控工况、同输入回放、全记录区间误差与覆盖率、接口运行证据 | 四源融合精度、长程自主航行和任务成功率仍需单独验证 |
| 第 6 章 | 归纳已完成的工程改进和条件性观察，列明实时性与泛化限制 | 不将开发检查中的最好数值拼接成最终结论 |

建议正文小节：**“水下退化条件下的双目一致性增强选择及视觉惯性定位验证”**。叙述顺序为退化条件—方法与公平性—图像/几何变化—完整轨迹与覆盖率—负面结果与适用范围。论文中的改进点可以定位为“面向 UUV 导航输入的成对处理和选择策略及其验证”，需清楚区分公开模型与本文工程实现。

定稿前优先补充：①每种正式工况至少 3 次独立采集与多次回放，给均值/标准差；②把相同对照传入外层 EKF，报告 VIO 与四源融合两层结果；③解决完整栈同步丢帧后单独测端到端实时性；④增加转弯、分支和较长航程；⑤用真实水下图像/水池轨迹检查是否仍有效。不要以新增示意图替代这些证据。

### 可用于正文的讨论草稿

为考察水下图像增强对 UUV 视觉惯性定位的实际影响，本文在保持碰撞几何和物理参数一致的条件下设置不同照明与纹理工况，并对每组采集数据进行同输入回放。增强策略以双目图像对为处理单位，联合评价描述子匹配的几何一致性与空间覆盖情况，在原图及多种增强候选之间进行带滞后的选择。该处理不改变相机采集时间戳，也不使用参考轨迹参与候选决策。通过关闭估计器内部直方图处理，使增强前端的作用能够在统一参数下进行比较。

本组短程仿真表明，自适应选择在低光照及低光照叠加弱纹理条件下减小了绝对轨迹误差，并保持了较高的轨迹时间覆盖率；然而，其相对位移误差并未同步降低，正常光照和单独弱纹理工况也未表现出绝对误差优势。由此可见，基于图像几何代理指标的候选选择与完整视觉惯性估计的最优性能之间仍存在差异，增强带来的特征变化并不能直接等价为导航精度提升。固定 MobileIE 在严重低光照场景中的明显漂移进一步说明，视觉外观改善不能替代轨迹评价，公开预训练模型在特定仿真成像条件下仍可能失效。

因此，当前结果支持将成对增强选择作为 UUV 导航输入预处理的一种有条件适用方案，并为后续策略改进提供可复现实验依据。考虑到本组试验采用约 45 秒的受控直管段数据，且精度评价使用降速回放，其结论限于本实验工况。后续应通过重复采集、完整融合链评价及真实水下试验，进一步分析选择策略对定位稳定性、局部运动估计和计算时延的共同影响。

## 6. 文件与复现

- [完整运行说明]({Path(__file__).parent/'README.md'})
- [精度汇总 CSV]({accuracy/'summary.csv'})
- [精度与覆盖率图]({dest/'navigation_accuracy.png'})（同目录有 PDF）
- [水下图像对照]({dest/'underwater_image_comparison.png'})（同目录有 PDF）
- [几何代理指标图]({dest/'frontend_geometry.png'})（代理指标，不是 SVIn 内部内点）
- [原图与自适应视频]({dest/'combined_raw_vs_adaptive.mp4'})
- [逐工况完整轨迹图与原始日志]({accuracy})
- [六组正式原始数据及缓存]({datasets_path(root)})

启动示例：

```bash
cd /home/zhuchao/uuv_sim_ws/research/visual_navigation
bash run.sh live profile:=combined method:=adaptive gui:=true
```

## 7. 公开方法来源

[MobileIE 原论文（ICCV 2025）](https://arxiv.org/abs/2507.01838)用于说明轻量增强模型的来源，不能用论文宣称的模型速度替代本机双目前端耗时。[OpenCV CLAHE 文档](https://docs.opencv.org/4.x/d6/dc7/group__imgproc__hist.html)对应对比度限制直方图均衡基线。[OKVIS 官方代码](https://github.com/ethz-asl/okvis)说明关键帧视觉惯性优化器来源；本次实际运行的是本地 SVIn/OKVIS 工程，具体参数与输出以保存配置和日志为准。
"""
    report_path = Path("/home/zhuchao/zy/洋的论文/最终论文/UUV水下视觉退化_仿真完善与实测结果_20261118.md")
    report_path.write_text(text)
    (dest / "实验报告.md").write_text(text)
    print(report_path)


def datasets_path(root):
    return root / "datasets_v2"


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("results", type=Path)
    p.add_argument("--report-only", action="store_true")
    a = p.parse_args()
    dest = a.results / "paper_artifacts" if a.report_only else build(a.results)
    report(a.results, dest)
