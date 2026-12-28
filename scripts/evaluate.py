#!/usr/bin/env python3
"""ATE, RPE (evo) and the KITTI drift metric of saved trajectories.

  evaluate.py 04 results/04/default.tum [more.tum ...] --csv results/04/metrics.csv
"""
import argparse, csv
from pathlib import Path

import numpy as np
from evo.core import metrics, sync
from evo.tools import file_interface

from kitti_io import load_gt_lidar, load_times, load_tum, write_tum

ROOT = Path(__file__).resolve().parents[1]


def kitti_error(gt, est):
    """Average drift over 100..800 m segments: percent and degrees per 100 m."""
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))]
    t, r = [], []
    for i in range(0, len(gt), 10):
        for L in range(100, 900, 100):
            j = np.argmax(d > d[i] + L)
            if d[j] <= d[i] + L:
                continue
            e = np.linalg.inv(np.linalg.inv(est[i]) @ est[j]) @ (np.linalg.inv(gt[i]) @ gt[j])
            t.append(np.linalg.norm(e[:3, 3]) / L)
            r.append(np.arccos(np.clip((np.trace(e[:3, :3]) - 1) / 2, -1, 1)) / L)
    return 100 * np.mean(t), 100 * np.degrees(np.mean(r)), len(t)


def evaluate(gt_file, gt, est_file):
    est = load_tum(est_file)
    assert len(est) == len(gt), f"{est_file}: {len(est)} poses, ground truth has {len(gt)}"
    ref, tr = sync.associate_trajectories(
        file_interface.read_tum_trajectory_file(str(gt_file)),
        file_interface.read_tum_trajectory_file(str(est_file)))
    rpe = metrics.RPE(metrics.PoseRelation.translation_part, 1, metrics.Unit.frames)
    rpe.process_data((ref, tr))
    rot = metrics.RPE(metrics.PoseRelation.rotation_angle_deg, 1, metrics.Unit.frames)
    rot.process_data((ref, tr))
    tr.align(ref, correct_scale=False)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, tr))
    k = kitti_error(gt, est)
    ms = np.loadtxt(str(est_file)[:-4] + ".ms")
    s = metrics.StatisticsType
    return dict(run=Path(est_file).stem, scans=len(est),
                ate_rmse_m=ape.get_statistic(s.rmse), ate_max_m=ape.get_statistic(s.max),
                rpe_rmse_m=rpe.get_statistic(s.rmse), rpe_rot_rmse_deg=rot.get_statistic(s.rmse),
                kitti_trans_pct=k[0], kitti_rot_deg_per_100m=k[1], kitti_segments=k[2],
                end_error_m=np.linalg.norm(est[-1][:3, 3] - gt[-1][:3, 3]),
                ms_mean=ms.mean(), ms_median=np.median(ms), ms_p95=np.percentile(ms, 95))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--data", type=Path, default=ROOT / "data")
    ap.add_argument("--csv", type=Path)
    a = ap.parse_args()
    gt = load_gt_lidar(a.data, a.sequence)
    gt_file = ROOT / "results" / a.sequence / "ground_truth.tum"
    gt_file.parent.mkdir(parents=True, exist_ok=True)
    write_tum(gt_file, load_times(a.data, a.sequence), gt)
    rows = [evaluate(gt_file, gt, r) for r in a.runs]
    for r in rows:
        print("  ".join(f"{k}={v:.4f}" if isinstance(v, float) else f"{k}={v}" for k, v in r.items()))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, rows[0].keys()); w.writeheader()
            w.writerows({k: f"{v:.5f}" if isinstance(v, float) else v for k, v in r.items()} for r in rows)


if __name__ == "__main__":
    main()
