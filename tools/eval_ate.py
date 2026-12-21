#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Evaluate ATE between an estimated trajectory and KITTI ground-truth poses.

Usage:
    python3 tools/eval_ate.py <estimated_trajectory> <kitti_poses_file>

Estimated trajectory format (written by the VO run):
    id tx ty tz qx qy qz qw          (T_wc, camera pose in world)

KITTI poses file format:
    12 numbers per line = 3x4 matrix [R | t]  (T_w_cam)

Notes:
    - Positions are aligned by a rigid SE(3) Umeyama transform (no scale),
      in the same way as the ATE shown in results/ate_plot.png.
    - Requires numpy.
"""
import sys

import numpy as np


def load_estimated(path):
    rows = []
    with open(path, "r") as f:
        for line in f:
            v = line.split()
            if len(v) >= 8:
                rows.append([float(x) for x in v[:8]])
    if not rows:
        raise SystemExit("cannot parse estimated trajectory: %s" % path)
    a = np.asarray(rows)
    return a[:, 1:4]  # id, tx, ty, tz, qx, qy, qz, qw -> tx, ty, tz


def load_kitti_poses(path):
    rows = []
    with open(path, "r") as f:
        for line in f:
            v = line.split()
            if len(v) >= 12:
                rows.append([float(x) for x in v[:12]])
    if not rows:
        raise SystemExit("cannot parse ground truth poses: %s" % path)
    m = np.asarray(rows).reshape(-1, 3, 4)
    return m[:, :, 3]  # translation part of T_w_cam


def umeyama(src, dst):
    """Rigid alignment (scale = 1) mapping src -> dst."""
    mu_s = src.mean(0)
    mu_d = dst.mean(0)
    cov = (dst - mu_d).T @ (src - mu_s) / len(src)
    u, d, vt = np.linalg.svd(cov)
    e = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        e[2, 2] = -1
    r = u @ e @ vt
    t = mu_d - r @ mu_s
    return r, t


def path_length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        raise SystemExit(1)

    est = load_estimated(sys.argv[1])
    gt = load_kitti_poses(sys.argv[2])
    n = min(len(est), len(gt))
    if len(est) != len(gt):
        print("warning: length mismatch: est=%d gt=%d, using first %d"
              % (len(est), len(gt), n))
    est, gt = est[:n], gt[:n]

    r, t = umeyama(est, gt)
    est_aligned = (r @ est.T).T + t
    err = np.linalg.norm(est_aligned - gt, axis=1)

    print("frames                : %d" % n)
    print("path length (est)     : %.1f m" % path_length(est))
    print("path length (gt)      : %.1f m" % path_length(gt))
    print("ATE (SE3 aligned) RMSE: %.2f m" % float(np.sqrt((err ** 2).mean())))
    print("ATE mean / max / end  : %.2f / %.2f / %.2f m"
          % (err.mean(), err.max(), err[-1]))


if __name__ == "__main__":
    main()
