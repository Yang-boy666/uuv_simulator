#!/usr/bin/env python3
"""Prepare cropped simulator screenshots and placeholder baseline plots.

The numeric values shipped with this script are illustrative placeholders.
Replace the two CSV files with statistics from repeated experiments before
using the plots as scientific results.
"""

from __future__ import annotations

import csv
import math
from collections import defaultdict
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parent
FONT_FILE = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FONT_NAME = "Noto Sans CJK JP"

METHODS = [
    "Stereo VIO",
    "VIO + DVL",
    "VIO + DVL + Depth",
    "Full system (Ours)",
]
METHOD_LABELS = {
    "Stereo VIO": "Stereo VIO",
    "VIO + DVL": "VIO + DVL",
    "VIO + DVL + Depth": "VIO + DVL + Depth",
    "Full system (Ours)": "完整系统（本文）",
}
CONDITIONS = [
    "Clear water",
    "Turbid water",
    "Low light",
    "DVL dropout",
    "Unseen pipe geometry",
]
CONDITION_LABELS = {
    "Clear water": "清水域\n（域内）",
    "Turbid water": "浑浊水体",
    "Low light": "弱光",
    "DVL dropout": "DVL掉线",
    "Unseen pipe geometry": "未见管型",
}
COLORS = ["#8DA0CB", "#66C2A5", "#FC8D62", "#E34A33"]


def configure_plot_style() -> None:
    mpl.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": [FONT_NAME, "DejaVu Sans"],
            "axes.unicode_minus": False,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.titleweight": "bold",
            "axes.titlesize": 13,
            "axes.labelsize": 11,
            "legend.frameon": False,
            "figure.facecolor": "white",
            "savefig.facecolor": "white",
        }
    )


def read_rows(filename: str) -> list[dict[str, str]]:
    with (ROOT / filename).open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def add_placeholder_note(fig: plt.Figure) -> None:
    fig.text(
        0.995,
        0.008,
        "示例占位数据｜必须替换为真实重复实验统计",
        ha="right",
        va="bottom",
        fontsize=8.5,
        color="#B22222",
        weight="bold",
    )


def save_figure(fig: plt.Figure, stem: str) -> None:
    fig.savefig(ROOT / f"{stem}.png", dpi=300, bbox_inches="tight")
    fig.savefig(ROOT / f"{stem}.pdf", bbox_inches="tight")
    plt.close(fig)


def summarize(rows: list[dict[str, str]], field: str) -> np.ndarray:
    lookup = {(row["condition"], row["method"]): float(row[field]) for row in rows}
    return np.array([[lookup[(condition, method)] for condition in CONDITIONS] for method in METHODS])


def plot_grouped_bars(
    values: np.ndarray,
    errors: np.ndarray,
    ylabel: str,
    title: str,
    stem: str,
    ylim: tuple[float, float],
    higher_is_better: bool,
) -> None:
    x = np.arange(len(CONDITIONS), dtype=float)
    width = 0.19
    fig, ax = plt.subplots(figsize=(11.2, 5.8))
    for index, method in enumerate(METHODS):
        offset = (index - 1.5) * width
        ax.bar(
            x + offset,
            values[index],
            width,
            yerr=errors[index],
            capsize=2.5,
            label=METHOD_LABELS[method],
            color=COLORS[index],
            edgecolor="white",
            linewidth=0.7,
        )
    ax.set_xticks(x, [CONDITION_LABELS[item] for item in CONDITIONS])
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.set_ylim(*ylim)
    ax.grid(axis="y", color="#D9D9D9", linewidth=0.7, alpha=0.8)
    ax.legend(ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.14), fontsize=9)
    direction = "越高越好" if higher_is_better else "越低越好"
    ax.text(0.0, 1.01, direction, transform=ax.transAxes, color="#555555", fontsize=9)
    add_placeholder_note(fig)
    fig.subplots_adjust(bottom=0.24)
    save_figure(fig, stem)


def plot_dropout_curve(rows: list[dict[str, str]]) -> None:
    grouped: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        grouped[row["method"]].append(row)

    fig, ax = plt.subplots(figsize=(8.8, 5.8))
    markers = ["o", "s", "^", "D"]
    for index, method in enumerate(METHODS):
        items = sorted(grouped[method], key=lambda item: float(item["dropout_pct"]))
        x = np.array([float(item["dropout_pct"]) for item in items])
        y = np.array([float(item["ate_rmse_m"]) for item in items])
        ci = np.array([float(item["ate_ci95_m"]) for item in items])
        ax.plot(
            x,
            y,
            marker=markers[index],
            linewidth=2.2,
            markersize=6,
            color=COLORS[index],
            label=METHOD_LABELS[method],
        )
        ax.fill_between(x, y - ci, y + ci, color=COLORS[index], alpha=0.14, linewidth=0)
    ax.set_xlabel("DVL随机掉线比例（%）")
    ax.set_ylabel("ATE RMSE（m）")
    ax.set_title("DVL掉线条件下的泛化鲁棒性")
    ax.set_xticks([0, 10, 30, 60])
    ax.set_ylim(0.0, 0.43)
    ax.grid(True, color="#D9D9D9", linewidth=0.7, alpha=0.8)
    ax.legend(loc="upper left", fontsize=9)
    ax.text(0.99, 0.02, "阴影：95% CI（示例）", transform=ax.transAxes, ha="right", fontsize=8.5, color="#666666")
    add_placeholder_note(fig)
    save_figure(fig, "08_baseline_dvl_dropout_curve_placeholder")


def plot_generalization_heatmap(values: np.ndarray) -> None:
    degradation = values / values[:, [0]]
    fig, ax = plt.subplots(figsize=(9.4, 4.9))
    image = ax.imshow(degradation, cmap="YlOrRd", vmin=1.0, vmax=max(3.2, float(degradation.max())))
    ax.set_xticks(np.arange(len(CONDITIONS)), [CONDITION_LABELS[item].replace("\n", " ") for item in CONDITIONS])
    ax.set_yticks(np.arange(len(METHODS)), [METHOD_LABELS[item] for item in METHODS])
    for row in range(degradation.shape[0]):
        for column in range(degradation.shape[1]):
            value = degradation[row, column]
            text_color = "white" if value > 2.1 else "#222222"
            ax.text(column, row, f"{value:.2f}×", ha="center", va="center", color=text_color, weight="bold", fontsize=10)
    colorbar = fig.colorbar(image, ax=ax, fraction=0.035, pad=0.025)
    colorbar.set_label("相对清水域ATE倍数（越低越稳健）")
    ax.set_title("跨水体与跨场景误差退化倍数")
    ax.tick_params(axis="x", rotation=15)
    add_placeholder_note(fig)
    fig.subplots_adjust(left=0.22, bottom=0.20)
    save_figure(fig, "09_baseline_generalization_heatmap_placeholder")


def fitted_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(FONT_FILE), size=size, index=0)


def crop_simulator_images() -> None:
    crops = {
        "gazebo_scene_overview_raw.png": (70, 64, 2560, 1600, "01_gazebo_scene_overview.png"),
        "gazebo_robot_medium_raw.png": (760, 260, 1940, 1080, "02_virtual_sensor_carrier_actual.png"),
        "gazebo_robot_side_raw.png": (860, 300, 2050, 1130, "03_virtual_sensor_carrier_side_actual.png"),
        "virtual_camera_view_raw.png": (70, 166, 2330, 1576, "04_virtual_left_camera_actual.png"),
    }
    for source_name, (left, top, right, bottom, output_name) in crops.items():
        source = ROOT / "raw" / source_name
        if not source.exists():
            raise FileNotFoundError(source)
        image = Image.open(source).convert("RGB")
        image.crop((left, top, right, bottom)).save(ROOT / output_name, quality=95)


def annotate_concept_image() -> None:
    source = Image.open(ROOT / "05_virtual_sensor_carrier_concept.png").convert("RGB")
    canvas = source.copy()
    draw = ImageDraw.Draw(canvas, "RGBA")
    width, height = canvas.size

    title_font = fitted_font(34)
    label_font = fitted_font(24)
    note_font = fitted_font(19)

    draw.rounded_rectangle((22, 20, 690, 77), radius=12, fill=(4, 31, 43, 205))
    draw.text((42, 29), "虚拟多传感器水下载体（概念示意）", font=title_font, fill=(255, 255, 255, 255))

    callouts = [
        ("双目相机", (825, 445), (520, 205)),
        ("IMU", (795, 185), (1040, 100)),
        ("前视声呐", (1200, 500), (1350, 250)),
        ("四波束DVL", (790, 650), (420, 790)),
        ("深度/压力计", (1030, 570), (1230, 765)),
    ]
    for text, target, box_origin in callouts:
        tx, ty = target
        bx, by = box_origin
        bbox = draw.textbbox((0, 0), text, font=label_font)
        box_w = bbox[2] - bbox[0] + 34
        box_h = bbox[3] - bbox[1] + 25
        line_end_x = bx if tx > bx else bx + box_w
        line_end_y = by + box_h // 2
        draw.line((tx, ty, line_end_x, line_end_y), fill=(255, 214, 79, 255), width=5)
        draw.ellipse((tx - 9, ty - 9, tx + 9, ty + 9), fill=(255, 214, 79, 255), outline=(20, 20, 20, 220), width=2)
        draw.rounded_rectangle((bx, by, bx + box_w, by + box_h), radius=10, fill=(4, 31, 43, 220), outline=(255, 214, 79, 255), width=2)
        draw.text((bx + 17, by + 7), text, font=label_font, fill=(255, 255, 255, 255))

    note = "AI生成概念图；器件位置为功能性示意，工程结构以Gazebo模型/Xacro为准"
    note_bbox = draw.textbbox((0, 0), note, font=note_font)
    note_width = note_bbox[2] - note_bbox[0]
    draw.rounded_rectangle((width - note_width - 48, height - 54, width - 18, height - 15), radius=8, fill=(4, 31, 43, 205))
    draw.text((width - note_width - 34, height - 49), note, font=note_font, fill=(255, 255, 255, 255))
    canvas.save(ROOT / "05_virtual_sensor_carrier_concept_annotated.png", quality=95)


def make_contact_sheet() -> None:
    panels = [
        ("01_gazebo_scene_overview.png", "(a) Gazebo管道水池仿真环境"),
        ("02_virtual_sensor_carrier_actual.png", "(b) BlueROV2虚拟传感器载体"),
        ("04_virtual_left_camera_actual.png", "(c) 左目虚拟相机实际输出"),
    ]
    panel_width, panel_height = 900, 560
    margin, caption_height = 35, 62
    sheet = Image.new("RGB", (panel_width + margin * 2, len(panels) * (panel_height + caption_height) + margin), "white")
    draw = ImageDraw.Draw(sheet)
    caption_font = fitted_font(28)
    for index, (filename, caption) in enumerate(panels):
        image = Image.open(ROOT / filename).convert("RGB")
        resampling = getattr(Image, "Resampling", Image).LANCZOS
        image.thumbnail((panel_width, panel_height), resampling)
        y = margin + index * (panel_height + caption_height)
        x = margin + (panel_width - image.width) // 2
        sheet.paste(image, (x, y + (panel_height - image.height) // 2))
        caption_bbox = draw.textbbox((0, 0), caption, font=caption_font)
        caption_x = margin + (panel_width - (caption_bbox[2] - caption_bbox[0])) // 2
        draw.text((caption_x, y + panel_height + 12), caption, font=caption_font, fill="#202020")
    sheet.save(ROOT / "10_simulator_evidence_contact_sheet.png", quality=95)


def main() -> None:
    configure_plot_style()
    crop_simulator_images()
    annotate_concept_image()
    make_contact_sheet()

    summary = read_rows("baseline_placeholder_summary.csv")
    ate = summarize(summary, "ate_rmse_m")
    ate_ci = summarize(summary, "ate_ci95_m")
    completeness = summarize(summary, "completeness_pct")
    completeness_ci = summarize(summary, "completeness_ci95_pct")

    plot_grouped_bars(
        ate,
        ate_ci,
        "ATE RMSE（m）",
        "水下跨条件定位精度基线对比",
        "06_baseline_ate_placeholder",
        (0.0, 0.66),
        higher_is_better=False,
    )
    plot_grouped_bars(
        completeness,
        completeness_ci,
        "轨迹完整率（%）",
        "水下跨条件轨迹完整率基线对比",
        "07_baseline_completeness_placeholder",
        (65.0, 102.0),
        higher_is_better=True,
    )
    plot_dropout_curve(read_rows("baseline_placeholder_dropout.csv"))
    plot_generalization_heatmap(ate)


if __name__ == "__main__":
    main()
