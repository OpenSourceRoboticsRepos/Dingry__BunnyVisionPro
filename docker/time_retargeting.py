#!/usr/bin/env python3
"""Run examples/retargeting/retargeting.py unchanged, timing every SeqRetargeting.retarget call.

Usage: python3 time_retargeting.py --stats out.json -- --robot-name ability --data-path ... --output-path ...
Also records the keypoint-vector residual |alpha*v_human - v_robot| (mm, first term of Eq. 1) and
joint-limit violations of the returned qpos.
"""
import json
import os
import runpy
import sys
import time

import numpy as np
from dex_retargeting.seq_retarget import SeqRetargeting

split = sys.argv.index("--")
stats_path = sys.argv[sys.argv.index("--stats") + 1]
script_args = sys.argv[split + 1:]
S = dict(ms=[], err_mm=[], limit_violations=0, n_dof=None, robot=None, mimic=None)
_orig = SeqRetargeting.retarget


def timed(self, ref_value, fixed_qpos=np.array([])):
    t = time.perf_counter()
    q = _orig(self, ref_value, fixed_qpos)
    S["ms"].append((time.perf_counter() - t) * 1000)
    opt = self.optimizer
    robot = opt.robot
    robot.compute_forward_kinematics(q)
    pos = np.array([robot.get_link_pose(robot.get_link_index(n))[:3, 3] for n in opt.computed_link_names])
    if hasattr(opt, "origin_link_indices"):
        vec = pos[np.asarray(opt.task_link_indices)] - pos[np.asarray(opt.origin_link_indices)]
        S["err_mm"].append(float(np.mean(np.linalg.norm(vec - ref_value * getattr(opt, 'scaling', 1.0), axis=1)) * 1000))
    lim = robot.joint_limits
    ex = np.maximum(lim[:, 0] - q, 0) + np.maximum(q - lim[:, 1], 0)
    active = np.zeros(len(q), dtype=bool)
    active[opt.idx_pin2target] = True
    if getattr(opt, "adaptor", None) is not None:  # mimic joints are not optimized, they are computed from their parents
        active[[robot.dof_joint_names.index(n) for n in opt.adaptor.mimic_joint_names] if hasattr(opt.adaptor, "mimic_joint_names") else []] = False
    excess = float(ex[active].max())
    S["max_limit_excess_rad"] = max(S.get("max_limit_excess_rad", 0.0), excess)
    S["max_mimic_limit_excess_rad"] = max(S.get("max_mimic_limit_excess_rad", 0.0), float(ex[~active].max()) if (~active).any() else 0.0)
    if excess > 2e-3:  # SLSQP returns values up to ~1e-3 rad outside the bounds (solver tolerance)
        S["limit_violations"] += 1
    S["n_dof"] = int(len(q))
    S["n_opt_dof"] = int(opt.opt_dof)
    S["type"] = type(opt).__name__
    S["mimic"] = bool(getattr(opt, "adaptor", None) is not None)
    return q


SeqRetargeting.retarget = timed

# Optional: RETARGET_TYPE=vector makes the example use the vector (instead of dexpilot) config of the same hand
if os.environ.get("RETARGET_TYPE"):
    import dex_retargeting.constants as C
    _orig_cfg = C.get_default_config_path
    C.get_default_config_path = lambda robot, rtype, hand: _orig_cfg(robot, C.RetargetingType[os.environ["RETARGET_TYPE"]], hand)
sys.argv = ["retargeting.py"] + script_args
try:
    runpy.run_path("/ws/BunnyVisionPro/examples/retargeting/retargeting.py", run_name="__main__")
finally:
    json.dump(S, open(stats_path, "w"))
    ms = np.array(S["ms"])
    print(f"[timing] {S['type']} mimic-adaptor={S['mimic']} qpos-dim={S['n_dof']} opt-dim={S['n_opt_dof']}: {len(ms)} retarget calls, "
          f"mean {ms.mean():.2f} ms, median {np.median(ms):.2f} ms, p95 {np.percentile(ms, 95):.2f} ms; "
          f"keypoint residual mean {np.mean(S['err_mm']) if S['err_mm'] else float('nan'):.1f} mm; "
          f"joint-limit violations (>2 mrad) {S['limit_violations']}, max excess {S.get('max_limit_excess_rad', 0):.4f} rad (mimic joints: {S.get('max_mimic_limit_excess_rad', 0):.4f} rad)", flush=True)
