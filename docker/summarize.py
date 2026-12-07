#!/usr/bin/env python3
"""Summarize the demo metrics and compare with Table 1 of the paper (replication helper)."""
import json
import os
import sys

import numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else "/out"
ok = True
PAPER = {"Retargeting (w/o loop joints)": 2.54, "Retargeting (loop joints ours)": 3.43, "Motion Control (IK only)": 0.74}


def st(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return "n/a"
    return f"mean {x.mean():.2f} / median {np.median(x):.2f} / p95 {np.percentile(x, 95):.2f} (n={len(x)})"


print("\n[demo] ===== offline retargeting example =====")
for robot in ("ability", "allegro", "svh", "ability_vector"):
    p = f"{out}/retarget_{robot}_stats.json"
    if not os.path.exists(p) or not os.path.exists(f"{out}/{robot}.pkl"):
        print(f"[demo] {robot}: MISSING")
        ok = False
        continue
    s = json.load(open(p))
    ok &= len(s["ms"]) == 900 and s["limit_violations"] == 0  # 450 frames x 2 hands
    print(f"[demo] {robot:8s} {s['type']} qpos-dim {s['n_dof']} opt-dim {s['n_opt_dof']} (mimic adaptor: {s['mimic']}): "
          f"time ms {st(s['ms'])}; keypoint residual mm {st(s['err_mm'])}; limit violations (>2 mrad) {s['limit_violations']} (max excess {s.get('max_limit_excess_rad', 0):.4f} rad; derived mimic joints: max excess {s.get('max_mimic_limit_excess_rad', 0):.4f} rad)")

print("\n[demo] ===== teleop pipeline (fake AVP -> detector -> server -> SAPIEN client) =====")
try:
    sv = json.load(open(f"{out}/server_stats.json"))
    cl = json.load(open(f"{out}/client_stats.json"))
except Exception as e:
    print(f"[demo] pipeline stats missing: {e}")
    sv, cl, ok = None, None, False
if sv and cl:
    rt = sv["retarget_ms"][0] + sv["retarget_ms"][1]
    print(f"[demo] server retargeting (vector, ability, no loop joints) ms: {st(rt)}")
    print(f"[demo] server retargeting keypoint residual mm: left {st(sv['retarget_err_mm'][0])}; right {st(sv['retarget_err_mm'][1])}")
    print(f"[demo] server IK step (pinocchio DLS, 1 call per 1/60 s timer) ms: {st(sv['ik_ms'])}")
    print(f"[demo] server IK residual: pos mm {st(sv['ik_pos_err_mm'])}; rot deg {st(sv['ik_rot_err_deg'])}")
    pub_rate = (sv["publish_count"] - 1) / max(1e-6, (sv["t_last_publish"] or 0) - (sv["t_first_publish"] or 0)) if sv["publish_count"] > 1 else 0
    print(f"[demo] server published {sv['publish_count']} commands ({pub_rate:.1f} Hz)")
    if not cl.get("started"):
        print("[demo] client never received a command")
        ok = False
    else:
        print(f"[demo] client: {cl['steps']} sim steps, {cl['cmd_updates']} distinct commands in {cl['duration_s']:.1f} s; "
              f"joint-limit violations (>2 mrad) {cl['limit_violations']} (max excess {cl['max_limit_excess_rad']:.4f} rad)")
        print(f"[demo] client contacts (penetration > 1 mm, step-count): {cl['contacts']}")
        top = sorted(cl["contact_pairs"].items(), key=lambda kv: -kv[1])[:5]
        for k, v in top:
            print(f"[demo]    {v:5d}  {k}")
        print(f"[demo] client ee tracking (SAPIEN FK of commanded arm qpos vs server target ee pose): "
              f"pos mm {st(cl['ee_pos_err_mm'])}; rot deg {st(cl['ee_rot_err_deg'])}")
        ok &= cl["cmd_updates"] > 100 and cl["limit_violations"] == 0
    ok &= sv["publish_count"] > 100

    print("\n[demo] ===== comparison with paper Table 1 (i7-12700KF, ms per call) =====")
    abil = json.load(open(f"{out}/retarget_ability_stats.json")) if os.path.exists(f"{out}/retarget_ability_stats.json") else None
    rows = [("Retargeting (w/o loop joints)", np.median(rt) if rt else np.nan, "server, vector, ability retargeting URDF (10 independent joints)"),
            ("Retargeting (loop joints ours)", np.median(abil["ms"]) if abil else np.nan, "example, dexpilot, dex-urdf ability hand with mimic joints"),
            ("Retargeting (loop joints ours)", np.median(json.load(open(f"{out}/retarget_ability_vector_stats.json"))["ms"]) if os.path.exists(f"{out}/retarget_ability_vector_stats.json") else np.nan, "example script with vector type, dex-urdf ability hand with mimic joints"),
            ("Motion Control (IK only)", np.median(sv["ik_ms"]) if sv["ik_ms"] else np.nan, "server, pinocchio IK, 100 iter max per call")]
    for name, ours, note in rows:
        print(f"[demo] {name:32s} paper {PAPER[name]:6.2f}  here {ours:6.2f}   ({note})")
    print("[demo] Motion Control + Coll. / + Sing. / + both (7.85 / 10.42 / 15.93 ms): not in the released code (README TODO)")

print(f"\n[demo] RESULT: {'PASS' if ok else 'FAIL'}")
