#!/usr/bin/env python3
"""Trajectory errors with rpg_trajectory_evaluation (the tool named in the README) and an independent cross-check."""
import contextlib
import io
import os
import shutil
import sys
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, os.environ.get('RPG_EVAL', '/opt/rpg_trajectory_evaluation/src/rpg_trajectory_evaluation'))
from trajectory import Trajectory  # noqa: E402


def rpg_errors(est, gt, align='se3'):
    """t_rel [%], r_rel [deg/m], ATE RMSE [m] and number of matched poses."""
    with tempfile.TemporaryDirectory() as work:
        shutil.copy(gt, os.path.join(work, 'stamped_groundtruth.txt'))
        shutil.copy(est, os.path.join(work, 'stamped_traj_estimate.txt'))
        with contextlib.redirect_stdout(io.StringIO()):
            traj = Trajectory(work, align_type=align, align_num_frames=-1)
            traj.compute_absolute_error()
            traj.compute_relative_errors()
        rel = traj.rel_errors.values()
        return dict(t_rel=float(np.mean(np.concatenate([r['rel_trans_perc'] for r in rel]))),
                    r_rel=float(np.mean(np.concatenate([r['rel_rot_deg_per_m'] for r in rel]))),
                    ate=float(traj.abs_errors['abs_e_trans_stats']['rmse']),
                    n=len(traj.p_es), scale=float(traj.scale))


def own_errors(est, gt):
    """Cross-check written from the definitions, with the ground truth interpolated at every estimated pose."""
    est, gt = np.loadtxt(est), np.loadtxt(gt)
    est = est[(est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])]
    stamps = est[:, 0]
    p_gt = np.stack([np.interp(stamps, gt[:, 0], gt[:, k]) for k in (1, 2, 3)], 1)
    r_gt = Slerp(gt[:, 0], Rotation.from_quat(gt[:, 4:8]))(stamps)
    p_es, r_es = est[:, 1:4], Rotation.from_quat(est[:, 4:8])
    # SE(3) alignment (Kabsch)
    c_es, c_gt = p_es.mean(0), p_gt.mean(0)
    u, _, vt = np.linalg.svd((p_gt - c_gt).T @ (p_es - c_es))
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    residual = (p_es - c_es) @ rot.T + c_gt - p_gt
    # relative errors over 10..50 % of the length
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p_gt, axis=0), axis=1))])
    trans, angle = [], []
    for part in (0.1, 0.2, 0.3, 0.4, 0.5):
        length = part * dist[-1]
        ends = np.searchsorted(dist, dist + length)
        i = np.nonzero(ends < len(dist))[0]
        j = ends[i]
        d_gt = r_gt[i].inv().apply(p_gt[j] - p_gt[i])
        d_es = r_es[i].inv().apply(p_es[j] - p_es[i])
        rel_gt, rel_es = r_gt[i].inv() * r_gt[j], r_es[i].inv() * r_es[j]
        trans.append(np.linalg.norm(d_es - d_gt, axis=1) / length * 100)
        angle.append(np.degrees(np.linalg.norm((rel_gt.inv() * rel_es).as_rotvec(), axis=1)) / length)
    return dict(t_rel=float(np.mean(np.concatenate(trans))), r_rel=float(np.mean(np.concatenate(angle))),
                ate=float(np.sqrt((residual ** 2).sum(1).mean())), n=len(est),
                xyz=np.sqrt((residual ** 2).mean(0)).round(2).tolist(), length=float(dist[-1]))


if __name__ == '__main__':
    for name in sys.argv[2:]:
        print(name)
        print('  rpg se3 ', rpg_errors(name, sys.argv[1]))
        print('  rpg sim3', rpg_errors(name, sys.argv[1], 'sim3'))
        print('  own se3 ', own_errors(name, sys.argv[1]))
