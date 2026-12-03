#!/usr/bin/env python3
"""离线轨迹评价：读 TUM 文件，计算 ATE（SE(3) 对齐，可选尺度）与 RPE。

用法：
  python3 offline_trajectory_eval.py truth.tum est.tum [--max-diff 0.08] \
      [--align se3|sim3|none] [--delta 1.0] [--delta-unit s]

输出：ATE RMSE/均值/中位数/P95/最大值、XYZ 分量误差、RPE 平移 RMSE、
有效关联点数与覆盖率。
"""
from __future__ import annotations

import argparse

import numpy as np


def read_tum(path: str):
    data = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            t = float(parts[0])
            p = np.array([float(parts[1]), float(parts[2]), float(parts[3])])
            q = np.array([float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])])
            data.append((t, p, q))
    return data


def associate(gt, est, max_diff):
    """最近邻时间关联，返回 [(t, p_gt, p_est)]。"""
    est_t = np.array([e[0] for e in est])
    est_p = np.array([e[1] for e in est])
    pairs = []
    for t, p, _q in gt:
        idx = int(np.argmin(np.abs(est_t - t)))
        if abs(est_t[idx] - t) <= max_diff:
            pairs.append((t, p, est_p[idx]))
    return pairs


def umeyama(src, dst, with_scale=False):
    """最小二乘对齐，返回 R, t(, s)。"""
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    m_src = src.mean(0)
    m_dst = dst.mean(0)
    src_c = src - m_src
    dst_c = dst - m_dst
    cov = src_c.T @ dst_c
    U, S, Vt = np.linalg.svd(cov)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    if with_scale:
        var = np.sum(src_c ** 2)
        s = np.trace(np.diag(S)) / var
    else:
        s = 1.0
    t = m_dst - s * R @ m_src
    return R, t, s


def stats(vals):
    vals = np.asarray(vals)
    return {
        "rmse": float(np.sqrt(np.mean(vals ** 2))),
        "mean": float(np.mean(vals)),
        "median": float(np.median(vals)),
        "p95": float(np.percentile(vals, 95)),
        "max": float(np.max(vals)),
        "n": int(len(vals)),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("gt")
    ap.add_argument("est")
    ap.add_argument("--max-diff", type=float, default=0.08)
    ap.add_argument("--align", choices=["se3", "sim3", "none"], default="se3")
    ap.add_argument("--delta", type=float, default=1.0)
    args = ap.parse_args()

    gt = read_tum(args.gt)
    est = read_tum(args.est)
    if not gt or not est:
        print("空轨迹：", args.gt, args.est)
        return

    pairs = associate(gt, est, args.max_diff)
    if not pairs:
        print("无有效关联点（max-diff 过小？）")
        return

    t = np.array([p[0] for p in pairs])
    p_gt = np.array([p[1] for p in pairs])
    p_est = np.array([p[2] for p in pairs])

    scale = 1.0
    if args.align in ("se3", "sim3"):
        R, tr, s = umeyama(p_est, p_gt, with_scale=(args.align == "sim3"))
        scale = s
        p_est_aligned = (s * (p_est @ R.T)) + tr
    else:
        p_est_aligned = p_est

    err = np.linalg.norm(p_est_aligned - p_gt, axis=1)
    st = stats(err)
    xyz = np.abs(p_est_aligned - p_gt)
    xyz_stats = {a: stats(xyz[:, i])["rmse"] for i, a in enumerate("xyz")}

    coverage_est = len(pairs) / len(gt) * 100.0
    print(f"轨迹点数: GT={len(gt)} EST={len(est)} 关联={len(pairs)} "
          f"(GT 覆盖率 {coverage_est:.1f}%)")
    print(f"对齐: {args.align}  scale={scale:.6f}")
    print(f"ATE  RMSE={st['rmse']:.6f} m  mean={st['mean']:.6f}  "
          f"median={st['median']:.6f}  P95={st['p95']:.6f}  max={st['max']:.6f}")
    print(f"ATE  XYZ RMSE: x={xyz_stats['x']:.6f} y={xyz_stats['y']:.6f} "
          f"z={xyz_stats['z']:.6f}")

    # RPE：固定时间间隔的相对平移误差（在关联序列上取间隔约 delta 的样本对）
    rpe_vals = []
    for a in range(len(t) - 1):
        for b in range(a + 1, len(t)):
            if t[b] - t[a] >= args.delta - 0.01:
                d_gt = np.linalg.norm(p_gt[b] - p_gt[a])
                d_est = np.linalg.norm(p_est_aligned[b] - p_est_aligned[a])
                rpe_vals.append(abs(d_est - d_gt))
                break
    if rpe_vals:
        rs = stats(rpe_vals)
        print(f"RPE  trans RMSE={rs['rmse']:.6f} m  mean={rs['mean']:.6f}  "
              f"max={rs['max']:.6f}  (delta={args.delta}s, n={rs['n']})")
    else:
        print("RPE  样本不足（delta 过大或轨迹过短）")


if __name__ == "__main__":
    main()
