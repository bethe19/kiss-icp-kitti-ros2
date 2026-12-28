#!/usr/bin/env python3
"""Figures of the report: trajectory, error along the path, voxel sweep.

  plot.py 04 --out report/figures
"""
import argparse, csv, re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from kitti_io import load_gt_lidar, load_tum

ROOT = Path(__file__).resolve().parents[1]
EST, GT, INK, SOFT, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e4e4e4"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": SOFT,
    "text.color": INK, "xtick.color": SOFT, "ytick.color": SOFT, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.spines.top": False,
    "axes.spines.right": False, "axes.titlesize": 9.5, "axes.titleweight": "bold",
    "axes.titlelocation": "left", "lines.linewidth": 1.8, "lines.solid_capstyle": "round",
    "savefig.dpi": 220, "svg.fonttype": "none"})


def align(gt, est):
    """Rigid (no scale) least-squares alignment of positions, as in ATE."""
    a, b = est[:, :3, 3], gt[:, :3, 3]
    ca, cb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((b - cb).T @ (a - ca))
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return (a - ca) @ R.T + cb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--run", default="default")
    ap.add_argument("--data", type=Path, default=ROOT / "data")
    ap.add_argument("--out", type=Path, default=ROOT / "report" / "figures")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    res = ROOT / "results" / a.sequence
    gt, est = load_gt_lidar(a.data, a.sequence), load_tum(res / f"{a.run}.tum")
    p, q = gt[:, :3, 3], est[:, :3, 3]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]

    # 1. trajectory: top view, then the two directions that show the drift
    fig, ax = plt.subplots(3, 1, figsize=(7.0, 4.9), height_ratios=[0.8, 1, 1])
    ax[0].plot(p[:, 0], p[:, 1], color=GT, lw=3.4, label="Ground truth")
    ax[0].plot(q[:, 0], q[:, 1], color=EST, label="KISS-ICP estimate")
    ax[0].set(title="Top view", xlabel="x, forward (m)", ylabel="y (m)")
    lim = max(12, np.abs(np.r_[p[:, 1], q[:, 1]]).max() + 4)
    ax[0].set_ylim(-lim, lim)
    ax[0].legend(frameon=False, ncols=2, loc="lower right", bbox_to_anchor=(1, 1.0), borderaxespad=0)
    for i, (k, name) in enumerate(((1, "Sideways position y"), (2, "Height z")), 1):
        ax[i].plot(s, p[:, k], color=GT, lw=3.0)
        ax[i].plot(s, q[:, k], color=EST)
        ax[i].set(title=name, ylabel="m", xlabel="distance travelled (m)" if i == 2 else "")
    fig.tight_layout(); fig.savefig(a.out / "trajectory.png"); plt.close(fig)

    # 2. absolute error after alignment, and relative error per frame
    ate = np.linalg.norm(align(gt, est) - p, axis=1)
    rel = np.linalg.inv(np.linalg.inv(gt[:-1]) @ gt[1:]) @ (np.linalg.inv(est[:-1]) @ est[1:])
    rpe = np.linalg.norm(rel[:, :3, 3], axis=1)
    fig, ax = plt.subplots(2, 1, figsize=(7.0, 3.7), sharex=True)
    for x, d, name, u, k in ((ax[0], ate, "Absolute error after alignment (ATE)", "m", 1),
                             (ax[1], rpe, "Relative error per scan (RPE)", "cm", 100)):
        rms = k * np.sqrt((d ** 2).mean())
        x.plot(s[-len(d):], k * d, color=EST, lw=1.6)
        x.axhline(rms, color=SOFT, lw=1.3, ls=(0, (5, 3)))
        x.set(title=name, ylabel=u, ylim=(0, None), xlim=(0, s[-1] * 1.2))
        x.text(s[-1] * 1.2, rms, f"RMSE {rms:.2f} {u}", va="bottom", ha="right", fontsize=8.5, color=INK)
    ax[1].set_xlabel("distance travelled (m)")
    fig.tight_layout(); fig.savefig(a.out / "error.png"); plt.close(fig)

    # 3. voxel sweep
    f = res / "voxel_sweep.csv"
    if f.exists():
        runs = {}
        for r in csv.DictReader(open(f)):
            runs.setdefault(float(re.search(r"voxel_([\d.]+)_r", r["run"])[1]), []).append(r)
        v = sorted(runs)
        fig, ax = plt.subplots(1, 3, figsize=(7.0, 2.7))
        for x, key, name in ((ax[0], "kitti_trans_pct", "KITTI drift (%)"),
                             (ax[1], "ate_rmse_m", "ATE (m)"),
                             (ax[2], "ms_mean", "Time per scan (ms)")):
            m = [np.mean([float(r[key]) for r in runs[k]]) for k in v]
            for k in v:
                x.plot([k] * len(runs[k]), [float(r[key]) for r in runs[k]], "o", ms=4, color=EST, alpha=.35, mew=0)
            x.plot(v, m, "-o", color=EST, ms=6.5, mec="white", mew=1.3)
            i = v.index(1.0)
            x.annotate(f"default\n{m[i]:.0f}" if key == "ms_mean" else f"default\n{m[i]:.2f}", (1.0, m[i]),
                       xytext=(14, 30) if key == "ms_mean" else (0, 12), textcoords="offset points", ha="center", fontsize=8.5)
            x.set(title=name, xlabel="voxel size (m)", ylim=(0, max(m) * 1.18), xticks=v)
            x.set_xticklabels([f"{k:g}" for k in v], fontsize=7.5)
            if key == "ms_mean":
                x.axhline(100, color=SOFT, lw=1.3, ls=(0, (5, 3)))
                x.text(2.05, 106, "lidar rate, 100 ms", ha="right", va="bottom", fontsize=7.5)
        fig.tight_layout(w_pad=1.2); fig.savefig(a.out / "voxel_sweep.png"); plt.close(fig)
    print("figures in", a.out)


if __name__ == "__main__":
    main()
