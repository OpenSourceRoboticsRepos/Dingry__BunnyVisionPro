#!/usr/bin/env python3
"""Run the unmodified bunny_teleop_server robot node (run_robot_server.main) with timing probes.

Replication helper: wraps, at run time, the two compute modules profiled in Table 1 of the paper
  - hand retargeting (SingleArmHandNode.update_last_retargeted_qpos -> dex_retargeting SeqRetargeting)
  - arm motion control (PinocchioMotionControl.step, damped-least-squares IK)
and also records the retargeting residual (|alpha*v_human - FK_robot| per keypoint vector, the
first term of Eq. 1) and the IK residual (target vs. reached end-effector pose).
Statistics are written to --stats (JSON) on SIGTERM/SIGINT.
"""
import json
import os
import signal
import sys
import threading
import time

import numpy as np
import pinocchio as pin
from pytransform3d import rotations

# sim_web_visualizer 0.6.0's package __init__ imports its SAPIEN-2 client, which breaks with SAPIEN 3
# (installed in this image for the client). The server only needs base_visualizer_client (and only
# when the web visualizer is enabled), so load that one module without the package __init__.
import importlib.util, types  # noqa: E402
_swv_dir = os.path.join(os.path.dirname(importlib.util.find_spec("meshcat").origin), "..", "sim_web_visualizer")
_pkg = types.ModuleType("sim_web_visualizer")
_pkg.__path__ = [os.path.abspath(_swv_dir)]
sys.modules["sim_web_visualizer"] = _pkg

from bunny_teleop_server.control.pinocchio_motion_control import PinocchioMotionControl
from bunny_teleop_server.main import run_robot_server
from bunny_teleop_server.nodes import bimanual_teleop_server_node as tsn

STATS_PATH = os.environ.get("BUNNY_SERVER_STATS", "/out/server_stats.json")
lock = threading.Lock()
S = dict(retarget_ms=[[], []], retarget_err_mm=[[], []], ik_ms=[], ik_pos_err_mm=[], ik_rot_err_deg=[],
         ik_iters_capped=0, publish_count=0, t_first_publish=None, t_last_publish=None)


def keypoint_vectors_error(optimizer, ref_value, qpos):
    """Mean |scaling * v_human - v_robot| over the optimizer's keypoint vectors, in mm."""
    robot = optimizer.robot
    robot.compute_forward_kinematics(qpos)
    names = optimizer.computed_link_names
    pos = np.array([robot.get_link_pose(robot.get_link_index(n))[:3, 3] for n in names])
    origin = pos[np.asarray(optimizer.origin_link_indices)]
    task = pos[np.asarray(optimizer.task_link_indices)]
    robot_vec = task - origin
    human_vec = ref_value * optimizer.scaling
    return float(np.mean(np.linalg.norm(robot_vec - human_vec, axis=1)) * 1000)


_orig_retarget = tsn.SingleArmHandNode.update_last_retargeted_qpos


def timed_retarget(self, joint):
    t = time.perf_counter()
    q = _orig_retarget(self, joint)
    dt = (time.perf_counter() - t) * 1000
    opt = self.retargeting.optimizer
    idx = opt.target_link_human_indices
    ref = joint[idx[1, :], :] - joint[idx[0, :], :]
    try:
        err = keypoint_vectors_error(opt, ref, q)
    except Exception as e:  # keep the server running even if the probe fails
        err = float("nan")
        print(f"[probe] retargeting error probe failed: {e}", flush=True)
    with lock:
        S["retarget_ms"][self.hand_index].append(dt)
        S["retarget_err_mm"][self.hand_index].append(err)
    return q


_orig_step = PinocchioMotionControl.step


def timed_step(self, pos, quat, repeat=1):
    t = time.perf_counter()
    _orig_step(self, pos, quat, repeat)
    dt = (time.perf_counter() - t) * 1000
    ee = self.compute_ee_pose(self.get_current_qpos())
    pos_err = float(np.linalg.norm(ee[:3] - pos) * 1000)
    q_err = rotations.concatenate_quaternions(rotations.q_conj(ee[3:7]), quat)
    rot_err = float(np.degrees(rotations.axis_angle_from_quaternion(q_err)[3]))
    with lock:
        S["ik_ms"].append(dt)
        S["ik_pos_err_mm"].append(pos_err)
        S["ik_rot_err_deg"].append(rot_err)


_orig_publish = tsn.TeleopServer.send_teleop_cmd


def counted_publish(self, target_qpos, ee_pose):
    _orig_publish(self, target_qpos, ee_pose)
    if self.pub_socket is not None:
        now = time.time()
        with lock:
            S["publish_count"] += 1
            S["t_first_publish"] = S["t_first_publish"] or now
            S["t_last_publish"] = now


# Upstream bug (bunny_teleop_server/utils/robot_utils.py, project_average_rotation): the gravity-aligned
# column is `gravity_dir * same_direction`, i.e. all zeros when that hand axis points *up*, and
# quaternion_from_matrix(strict_check=True) then raises. With palm-down calibration (docs) the axis points
# down and the bug is not hit; the recorded stream has the hands upright (fingers up), so it is.
# Fixed version: use -gravity_dir in that case (same function otherwise).
from bunny_teleop_server.nodes import bimanual_hand_monitor_node as hmn  # noqa: E402
from pytransform3d import coordinates  # noqa: E402


def project_average_rotation_fixed(quat_list):
    gravity_dir = np.array([0, 0, -1])
    last_mat = rotations.matrix_from_quaternion(quat_list[-1, :])
    gq = gravity_dir @ last_mat
    k = int(np.argmax(np.abs(gq)))
    sign = 1.0 if gq[k] > 0 else -1.0
    n1, n2 = (k + 1) % 3, (k + 2) % 3
    angles = []
    for q in quat_list:
        d = rotations.matrix_from_quaternion(q)[:3, n1]
        d[2] = 0
        angles.append(coordinates.spherical_from_cartesian(d)[2])
    angle = np.mean(angles)
    m = np.zeros([3, 3])
    m[:3, k] = gravity_dir * sign
    m[:3, n1] = [np.cos(angle), np.sin(angle), 0]
    m[:3, n2] = np.cross(m[:3, k], m[:3, n1])
    S["gravity_axis_sign_fix_used"] = S.get("gravity_axis_sign_fix_used", 0) + int(sign < 0)
    return rotations.quaternion_from_matrix(m, strict_check=True)


if os.environ.get("BUNNY_FIX_GRAVITY_PROJECTION", "1") == "1":
    hmn.project_average_rotation = project_average_rotation_fixed

tsn.SingleArmHandNode.update_last_retargeted_qpos = timed_retarget
PinocchioMotionControl.step = timed_step
tsn.TeleopServer.send_teleop_cmd = counted_publish


def dump(*_):
    with lock:
        json.dump(S, open(STATS_PATH, "w"))
    print(f"[probe] server stats written to {STATS_PATH}", flush=True)
    os._exit(0)


signal.signal(signal.SIGTERM, dump)
signal.signal(signal.SIGINT, dump)

if __name__ == "__main__":
    sys.argv = ["run_robot_server"] + sys.argv[1:]
    run_robot_server.main()
