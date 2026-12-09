#!/usr/bin/env python3
"""Evaluate LAMM multi-session map merging on the KITTI00 test data against KITTI00 ground truth.

  eval_merge.py DATA_DIR GT_FILE [--sessions 3] [--result-dir DATA_DIR/pose_correct]

DATA_DIR: test_data folder (<s>.txt input odometry, optional <s>.idx = original 1-based scan indices
when the data was subsampled by fetch_test_data.py, pose_correct/<s>.txt = merged output).
GT_FILE: btc_test-master/gt/kitti_00.txt (x y z qw qx qy qz per scan, sessions concatenated).
Reports the RMSE of the ATE (m) after a single SE(3) alignment of all sessions to the GT
(the paper's Table II metric), for the merged result and for the unmerged input.
"""
import argparse, os, sys
import numpy as np


def load_xyz(path, cols=(1, 2, 3)):
    rows = [l.split() for l in open(path) if l.strip()]
    return np.array([[float(r[c]) for c in cols] for r in rows])


def umeyama(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    U, S, Vt = np.linalg.svd(H)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    return R, md - R @ ms


def ate(est, gt):
    R, t = umeyama(est, gt)
    e = (est @ R.T + t) - gt
    return float(np.sqrt((e ** 2).sum(1).mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data")
    ap.add_argument("gt")
    ap.add_argument("--sessions", type=int, default=3)
    ap.add_argument("--result-dir", default=None)
    a = ap.parse_args()
    res_dir = a.result_dir or os.path.join(a.data, "pose_correct")
    gt_all = load_xyz(a.gt, (0, 1, 2))
    # session lengths in the full data set (KITTI00 split: 1455 / 1439 / 1646 scans)
    full_len = [1455, 1439, 1646]
    off = np.cumsum([0] + full_len)
    est_m, est_i, gts = [], [], []
    for s in range(a.sessions):
        inp = load_xyz(os.path.join(a.data, f"{s}.txt"))
        out = load_xyz(os.path.join(res_dir, f"{s}.txt"))
        idx_f = os.path.join(a.data, f"{s}.idx")
        idx = np.loadtxt(idx_f, dtype=int).reshape(-1) if os.path.exists(idx_f) else np.arange(1, len(inp) + 1)
        n = min(len(inp), len(out), len(idx))
        if n != len(inp) or n != len(out):
            print(f"[eval] warning: session {s}: input {len(inp)} / output {len(out)} / idx {len(idx)} poses")
        g = gt_all[off[s] + idx[:n] - 1]
        print(f"[eval] session {s}: {n} poses, odometry-only ATE (own alignment) = {ate(inp[:n], g):.3f} m")
        est_m.append(out[:n]); est_i.append(inp[:n]); gts.append(g)
    G = np.vstack(gts)
    a_in = ate(np.vstack(est_i), G)
    a_m = ate(np.vstack(est_m), G)
    print(f"[eval] ATE RMSE unmerged input (sessions in their own frames): {a_in:.3f} m")
    print(f"[eval] ATE RMSE LAMM merged ({a.sessions} sessions, one SE3 alignment): {a_m:.3f} m")
    print(f"MERGE_ATE {a_m:.4f} UNMERGED_ATE {a_in:.4f}")


if __name__ == "__main__":
    sys.exit(main())
