#!/usr/bin/env python3
"""Evaluate full recorded trajectories, never hide failed initializations."""
import argparse
import csv
import json
import sqlite3
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def truth(dataset):
    db = sqlite3.connect(
        f'file:{next((dataset/"bag").glob("*.db3"))}?mode=ro', uri=True
    )
    rows = []
    for (blob,) in db.execute(
        'SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name="/ground_truth/odom") ORDER BY timestamp'
    ):
        m = deserialize_message(blob, Odometry)
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        rows.append(
            [
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                p.x,
                p.y,
                p.z,
                q.x,
                q.y,
                q.z,
                q.w,
            ]
        )
    values = np.array(rows)
    _, i = np.unique(values[:, 0], return_index=True)
    values = values[i]
    # OKVIS T_BS=I tracks the IMU origin, 58/-21/18 mm from base_link.
    values[:, 1:4] += Rotation.from_quat(values[:, 4:8]).apply([0.058, -0.021, 0.018])
    db.close()
    return values


def interpolate(values, t):
    p = np.column_stack([np.interp(t, values[:, 0], values[:, i]) for i in range(1, 4)])
    q = Slerp(values[:, 0], Rotation.from_quat(values[:, 4:8]))(t)
    return p, q


def evaluate(run):
    meta = json.loads((run / "run.json").read_text())
    gt = truth(Path(meta["dataset"]))
    data = np.genfromtxt(run / "vio.csv", delimiter=",", skip_header=1)
    result = {
        "dataset": Path(meta["dataset"]).name,
        "method": meta["method"],
        "status": "no_trajectory",
        "samples": 0,
        "coverage": 0.0,
        "ate_rmse_m": None,
        "rpe_1s_rmse_m": None,
        "attitude_rmse_deg": None,
        "initialization_delay_s": None,
        "max_gap_s": None,
        "max_position_error_m": None,
        "path_length_m": float(
            np.linalg.norm(np.diff(gt[:, 1:4], axis=0), axis=1).sum()
        ),
    }
    if (run / "status.json").exists() and json.loads(
        (run / "status.json").read_text()
    ).get("replay_exit") != 0:
        result["status"] = "execution_failed"
        return result, None, gt
    if data.size == 0 or data.ndim < 2 or len(data) < 3:
        return result, None, gt
    data = data[np.isfinite(data).all(axis=1)]
    _, idx = np.unique(data[:, 0], return_index=True)
    data = data[idx]
    data = data[(data[:, 0] >= gt[0, 0]) & (data[:, 0] <= gt[-1, 0])]
    if len(data) < 3:
        return result, None, gt
    t = data[:, 0]
    p, q = interpolate(gt, t)
    e = data[:, 1:4]
    qe = Rotation.from_quat(data[:, 4:8])
    alignment = q[0] * qe[0].inv()
    aligned = alignment.apply(e - e[0]) + p[0]
    qa = alignment * qe
    errors = np.linalg.norm(aligned - p, axis=1)
    angles = np.rad2deg((q.inv() * qa).magnitude())
    # Coverage on fixed 10 Hz truth grid; no interpolation across >0.3 s gaps.
    grid = np.arange(gt[0, 0], gt[-1, 0], 0.1)
    right = np.searchsorted(t, grid)
    valid = (right > 0) & (right < len(t))
    j = np.clip(right, 1, len(t) - 1)
    valid &= t[j] - t[j - 1] <= 0.300001
    endpoints = t + 1.0
    usable = endpoints <= t[-1]
    start_idx = np.where(usable)[0]
    rp = []
    if len(start_idx):
        end = endpoints[usable]
        pe = np.column_stack([np.interp(end, t, aligned[:, i]) for i in range(3)])
        pg, qg = interpolate(gt, end)
        for k, index in enumerate(start_idx):
            segment = t[(t >= t[index]) & (t <= end[k])]
            if len(segment) < 2 or np.max(np.diff(segment)) > 0.300001:
                continue
            de = qa[index].inv().apply(pe[k] - aligned[index])
            dg = q[index].inv().apply(pg[k] - p[index])
            rp.append(np.linalg.norm(de - dg))
    result.update(
        status="ok" if valid.mean() >= 0.9 else "partial",
        samples=len(t),
        coverage=float(valid.mean()),
        ate_rmse_m=float(np.sqrt(np.mean(errors ** 2))),
        rpe_1s_rmse_m=float(np.sqrt(np.mean(np.square(rp)))) if rp else None,
        attitude_rmse_deg=float(np.sqrt(np.mean(angles ** 2))),
        initialization_delay_s=float(t[0] - gt[0, 0]),
        max_gap_s=float(np.max(np.diff(t))),
    )
    result["max_position_error_m"] = float(errors.max())
    if result["ate_rmse_m"] > result["path_length_m"]:
        result["status"] = "diverged_ate_exceeds_path_length"
    np.savetxt(
        run / "aligned_evaluation.csv",
        np.column_stack([t, aligned, p, errors, angles]),
        delimiter=",",
        header="t,x,y,z,gt_x,gt_y,gt_z,position_error_m,attitude_error_deg",
        comments="",
    )
    return result, np.column_stack([t, aligned, errors]), gt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", type=Path)
    args = parser.parse_args()
    rows = []
    by_dataset = {}
    for manifest in sorted(args.runs.glob("*/*/run.json")):
        run = manifest.parent
        if not (run / "vio.csv").exists() or not (run / "status.json").exists():
            continue
        row, curve, gt = evaluate(run)
        rows.append(row)
        by_dataset.setdefault(row["dataset"], []).append((row, curve, gt))
        (run / "metrics.json").write_text(json.dumps(row, indent=2))
    if not rows:
        raise SystemExit("No finished trajectories found")
    with (args.runs / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.runs / "summary.json").write_text(json.dumps(rows, indent=2))
    for dataset, items in by_dataset.items():
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        gt = items[0][2]
        ax[0].plot(gt[:, 1], gt[:, 2], color="black", label="Ground truth (IMU origin)")
        for row, curve, _ in items:
            if curve is None:
                continue
            ax[0].plot(curve[:, 1], curve[:, 2], label=row["method"])
            ax[1].plot(
                curve[:, 0] - gt[0, 0],
                curve[:, 4],
                label=f"{row['method']} ({row['coverage']:.1%})",
            )
        ax[0].set(
            xlabel="World x (m)",
            ylabel="World y (m)",
            title="Initial-pose alignment, no scale fit",
        )
        ax[1].set(
            xlabel="Time (s)",
            ylabel="Position error (m)",
            title="Full recorded trajectory / coverage",
        )
        if any(curve is not None and curve[:, 4].max() > 1 for _, curve, _ in items):
            ax[1].set_yscale("symlog", linthresh=0.01)
            ax[1].set_ylabel("Position error (m, symlog scale)")
        for a in ax:
            a.grid(alpha=0.3)
            a.legend(fontsize=8)
        fig.suptitle(dataset)
        fig.tight_layout()
        for ext in ["png", "pdf"]:
            fig.savefig(args.runs / (dataset + "_trajectory." + ext), dpi=180)
        plt.close(fig)
    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
