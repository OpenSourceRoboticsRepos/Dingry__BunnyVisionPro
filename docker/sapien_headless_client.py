#!/usr/bin/env python3
"""Headless version of examples/sapien/sapien_teleop_example.py (replication helper).

Same scene, robots (2x XArm7 + Ability hand), base poses, init qpos and TeleopClient initialization
as the upstream example, but without the Vulkan viewer: a physics-only SAPIEN scene is stepped at
60 Hz and the received teleop commands are checked:
  - command rate received from the server,
  - joint-limit violations of the commanded qpos (URDF limits),
  - contacts after each physics step (robot-robot, robot self, robot-table),
  - end-effector tracking: ee_link pose reached by the commanded qpos (SAPIEN FK) vs. the
    target end-effector pose sent by the server.
Writes JSON metrics to --out and exits after the command stream has been idle for --idle seconds.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import sapien
from pytransform3d import rotations

from bunny_teleop.bimanual_teleop_client import TeleopClient
from bunny_teleop.init_config import BimanualAlignmentMode


def make_scene():
    try:
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
        mode = "physics-only (no render system)"
    except Exception:
        scene = sapien.Scene()
        mode = "default"
    scene.set_timestep(1 / 60)
    return scene, mode


def load_without_visuals(scene, loader, path):
    """loader.load() would build render components (needs a Vulkan device with the SAPIEN extensions);
    parse the URDF and drop the visual records so only the physics articulation is built."""
    builders, _, _ = loader.parse(path)
    ab = builders[0]
    for lb in ab.link_builders:
        lb.visual_records = []
    ab.set_scene(scene)
    return ab.build(fix_root_link=True)


def create_table(scene, table_half_size=(0.8, 0.8, 0.025)):
    builder = scene.create_actor_builder()
    top_pose = sapien.Pose([0, 0, -table_half_size[2]])
    mat = sapien.physx.PhysxMaterial(1, 0.5, 0.01)
    builder.add_box_collision(pose=top_pose, half_size=table_half_size, material=mat)
    return builder.build_static("table")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--assets", default="/ws/BunnyVisionPro/examples/assets")
    p.add_argument("--port", type=int, default=5500)
    p.add_argument("--host", default="localhost")
    p.add_argument("--idle", type=float, default=3.0)
    p.add_argument("--timeout", type=float, default=180.0)
    p.add_argument("--out", default="/out/client_stats.json")
    args = p.parse_args()

    asset_path = Path(args.assets)
    scene, mode = make_scene()
    print(f"[client] SAPIEN {sapien.__version__} scene: {mode}", flush=True)
    loader = scene.create_urdf_loader()
    loader.fix_root_link = True
    loader.load_multiple_collisions_from_file = True
    left_robot = load_without_visuals(scene, loader, str(asset_path / "urdf/assembly/xarm7_ability/xarm7_ability_left_hand.urdf"))
    right_robot = load_without_visuals(scene, loader, str(asset_path / "urdf/assembly/xarm7_ability/xarm7_ability_right_hand.urdf"))
    # (the upstream example also adds a visual ground plane at z=-1, unreachable by the fixed-base arms; omitted)

    left_base, right_base = sapien.Pose([0, 0.5, 0]), sapien.Pose([0, -0.5, 0])
    left_robot.set_pose(left_base)
    right_robot.set_pose(right_base)
    init_qpos = np.array([-0.03141593, 0.13439035, 0.03141593, 0.23911011, 3.14159265, 1.46433124, -0.00349066] + [0] * 10)
    left_robot.set_qpos(init_qpos)
    right_robot.set_qpos(init_qpos)
    names = ([j.name for j in left_robot.get_active_joints()], [j.name for j in right_robot.get_active_joints()])
    for robot in (left_robot, right_robot):
        for joint in robot.get_active_joints():
            joint.set_drive_properties(10000, 500)
    table = create_table(scene)
    robots = (left_robot, right_robot)
    limits = [np.array([j.limit[0] for j in r.get_active_joints()]) for r in robots]
    ee_links = [next(l for l in r.get_links() if l.name == "ee_link") for r in robots]
    print(f"[client] robots loaded: dof {left_robot.dof} + {right_robot.dof}; joints {names[0]}", flush=True)

    client = TeleopClient(port=args.port, cmd_dims=(left_robot.dof, right_robot.dof), host=args.host)
    client.send_init_config(
        robot_base_pose=(np.concatenate([left_base.p, left_base.q]), np.concatenate([right_base.p, right_base.q])),
        init_qpos=(init_qpos, init_qpos),
        joint_names=names,
        align_gravity_dir=True,
        bimanual_alignment_mode=BimanualAlignmentMode.ALIGN_SEPARATELY,
    )
    print("[client] init config sent; waiting for the server to finish operator calibration", flush=True)
    t_start = time.time()
    while not client.started:
        if time.time() - t_start > args.timeout:
            print("[client] ERROR: server never started", flush=True)
            json.dump(dict(started=False), open(args.out, "w"))
            return
        time.sleep(0.01)
    print(f"[client] teleop started after {time.time() - t_start:.1f} s", flush=True)

    link_owner = {}
    for k, r in enumerate(robots):
        for l in r.get_links():
            link_owner[l.entity] = (k, l.name)
    stats = dict(steps=0, cmd_updates=0, limit_violations=0, max_limit_excess_rad=0.0,
                 contacts=dict(robot_robot=0, self_=0, robot_table=0), contact_pairs={},
                 ee_pos_err_mm=[], ee_rot_err_deg=[], qpos_range=None)
    last_cmd, last_change = None, time.time()
    qmin = [np.full(r.dof, np.inf) for r in robots]
    qmax = [np.full(r.dof, -np.inf) for r in robots]
    dt = 1 / 60
    next_t = time.time()
    while time.time() - t_start < args.timeout:
        cmd = client.get_teleop_cmd()
        ee_target = client.get_ee_pose()
        cmd = (cmd[0].copy(), cmd[1].copy())
        if last_cmd is None or any(not np.array_equal(a, b) for a, b in zip(cmd, last_cmd)):
            stats["cmd_updates"] += 1
            last_change = time.time()
        elif time.time() - last_change > args.idle:
            break
        last_cmd = cmd
        for k, r in enumerate(robots):
            q = cmd[k]
            lo, hi = limits[k][:, 0], limits[k][:, 1]
            excess = np.maximum(lo - q, 0) + np.maximum(q - hi, 0)
            stats["max_limit_excess_rad"] = max(stats["max_limit_excess_rad"], float(excess.max()))
            if np.any(excess > 2e-3):  # the SLSQP hand retargeting returns up to ~1e-3 rad outside bounds
                stats["limit_violations"] += 1
            qmin[k], qmax[k] = np.minimum(qmin[k], q), np.maximum(qmax[k], q)
            r.set_qf(r.compute_passive_force())
            r.set_qpos(q)
            for j, v in zip(r.get_active_joints(), q):
                j.set_drive_target(v)
            # FK check: ee_link pose in the robot base frame vs the server's target ee pose (base frame)
            ee = r.get_root_pose().inv() * ee_links[k].get_entity_pose()
            tgt = ee_target[k]
            if np.linalg.norm(tgt[3:7]) > 0.5:
                stats["ee_pos_err_mm"].append(float(np.linalg.norm(ee.p - tgt[:3]) * 1000))
                qd = rotations.concatenate_quaternions(rotations.q_conj(ee.q), tgt[3:7])
                stats["ee_rot_err_deg"].append(float(np.degrees(rotations.axis_angle_from_quaternion(qd)[3])))
        scene.step()
        for c in scene.get_contacts():
            if not any(pt.separation < -1e-3 for pt in c.points):
                continue
            a, b = link_owner.get(c.bodies[0].entity), link_owner.get(c.bodies[1].entity)
            if a is None and b is None:
                continue
            if a is None or b is None:
                kind = "robot_table"
            elif a[0] != b[0]:
                kind = "robot_robot"
            else:
                kind = "self_"
            stats["contacts"][kind] += 1
            key = f"{a} - {b}"
            stats["contact_pairs"][key] = stats["contact_pairs"].get(key, 0) + 1
        stats["steps"] += 1
        next_t += dt
        time.sleep(max(0.0, next_t - time.time()))
    stats["duration_s"] = time.time() - t_start
    stats["qpos_range"] = [[qmin[k].tolist(), qmax[k].tolist()] for k in range(2)]
    stats["started"] = True
    json.dump(stats, open(args.out, "w"))
    e = np.array(stats["ee_pos_err_mm"]) if stats["ee_pos_err_mm"] else np.array([np.nan])
    print(f"[client] {stats['steps']} sim steps, {stats['cmd_updates']} distinct commands, "
          f"limit violations {stats['limit_violations']}, contacts {stats['contacts']}, "
          f"ee pos err median {np.median(e):.2f} mm", flush=True)


if __name__ == "__main__":
    main()
