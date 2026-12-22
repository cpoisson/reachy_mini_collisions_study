"""Reproduce, one command per finding, the numbers reported to Pollen (docs/upstream/collision_model_report.md).

Compares Pollen's coarse collision meshes (reachy_mini 1.15.1, assets/collision/coarse) with Pollen's visual
meshes of the same release, and with the refined pieces of this study. Offline; no robot is used.

  python experiments/02_convex_geometry/compare_to_pollen.py head       # finding (a): 70-vertex head hull vs visual head
  python experiments/02_convex_geometry/compare_to_pollen.py shell      # finding (b): 7 shell blocks vs visual shell
  python experiments/02_convex_geometry/compare_to_pollen.py placement  # finding (c): where the placement comes from
  python experiments/02_convex_geometry/compare_to_pollen.py rest       # finding (d): clearance at Pollen's retract poses
  python experiments/02_convex_geometry/compare_to_pollen.py all

`rest` needs the emotions library (huggingface_hub, or EMO_DIR) and data/played_2026-12-16/waiting.json.
Each number printed is the one in experiments/02_convex_geometry/README.md (fit_coarse.txt, eval_refined.txt)."""

import argparse
import os
import re

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import URDF_DIR, pose_from_q, q_from_pose, to_body_frame
from convex_model import ConvexModel
from fit import head_fit, load_dir, shell_fit
from geom import SLEEP_HEAD_POSE, T_HEAD, T_SHELL, coarse_blocks, coarse_head, real_head_hull, real_head_parts, real_shell_watertight


def head():
    import trimesh
    ch = coarse_head()
    real = trimesh.util.concatenate(list(real_head_parts().values()))
    print(f"Pollen head hull head_one_3dprint_collider_0: {len(ch.vertices)} vertices; exact hull of the 1.15.1 visual head: "
          f"{len(real_head_hull().vertices)} vertices; visual head has {len(real.vertices)} vertices")
    hf = head_fit([ch], real_head_parts())
    print("lower 40 mm of the head, Pollen hull minus visual head (rays toward the head centre, head at neutral pose):")
    print(f"  real head pokes out of Pollen's hull by up to {hf['too_small_max']:.1f} mm")
    print(f"  Pollen's hull is bigger than the head by up to {hf['too_big_max']:.1f} mm (p95 {hf['too_big_p95']:.1f}); mean |gap| {hf['mean_abs']:.2f} mm")
    he = head_fit([real_head_hull()], real_head_parts())
    print(f"exact hull for comparison: mean |gap| {he['mean_abs']:.2f} mm, never smaller (too small max {he['too_small_max']:.2f}), "
          f"bigger by up to {he['too_big_max']:.1f} mm (lens hollows)")


def shell():
    S = real_shell_watertight()
    for label, pieces in (("Pollen coarse (7 blocks)", coarse_blocks()), ("refined 60", load_dir("assets/meshes/shell_rim_60"))):
        sf = shell_fit(pieces, S)
        w, c = sf["rim_inner_wall"], sf["rim_crest"]
        print(f"{label}: rim band = 0-25 mm below the local crest")
        print(f"  inner wall: mean |gap| {w['mean_abs']:.1f} mm, p95 {w['p95_abs']:.1f}; too big (intrudes into the opening) up to {w['too_big_max']:.1f} mm; "
              f"too small up to {w['too_small_max']:.1f} mm; rays through no piece {w['see_through_frac']:.0%}")
        print(f"  crest too low: median {c['too_low_p50']:.1f}, p95 {c['too_low_p95']:.1f}, max {c['too_low_max']:.1f} mm")
        for n, s in sf["sectors"].items():
            print(f"    sector {n:11s} crest z {s['crest_z']:5.1f} mm: crest too low max {s['crest_low_max']:4.1f}, wall too big max {s['wall_big_max']:4.1f}")


def placement():
    urdf = os.path.join(URDF_DIR, "robot_simple_collision.urdf")
    txt = open(urdf).read()
    comments = re.findall(r"<!--(.*?)-->", txt, re.S)
    live = re.sub(r"<!--.*?-->", "", txt, flags=re.S)
    cm = [c for c in comments if "collision/coarse" in c]
    print(f"{os.path.relpath(urdf, os.path.dirname(os.path.dirname(urdf)))}")
    print(f"  references to collision/coarse inside XML comments: {sum(c.count('collision/coarse') for c in cm)}; outside comments: {live.count('collision/coarse')}")
    print(f"  live <collision> elements: {live.count('<collision ')} (box/cylinder primitives); coarse placements are only in the commented block")
    mj = open(os.path.join(URDF_DIR, "../mjcf/reachy_mini.xml")).read()
    sh = re.findall(r'<geom type="mesh" class="collision" pos="([^"]+)" quat="([^"]+)" mesh="body_top_3dprint_collider', mj)
    hd = re.findall(r'<geom type="mesh" class="collision" pos="([^"]+)" quat="([^"]+)" mesh="head_one_3dprint_collider_0"', mj)
    print(f"  mjcf/reachy_mini.xml: {len(sh)} shell collider geoms and {len(hd)} head collider geom, live (not commented)")
    for name, T, (pos, quat) in (("shell", T_SHELL, sh[0]), ("head", T_HEAD, hd[0])):
        p = np.array(pos.split(), float)
        w, x, y, z = np.array(quat.split(), float)
        R = Rot.from_quat([x, y, z, w]).as_matrix()
        print(f"  {name}: mjcf placement vs commented-URDF placement used by this study: position diff {np.linalg.norm(p - T[:3, 3]) * 1e3:.3f} mm, "
              f"rotation diff {np.degrees(np.linalg.norm(Rot.from_matrix(R.T @ T[:3, :3]).as_rotvec())):.3f} deg")


def rest():
    import motions
    from eval_refined import runs
    R = runs()
    models = {"Pollen coarse": ("coarse", "coarse"), "refined 60 + exact head hull": ("assets/meshes/shell_rim_60", "hull")}
    poses = {"SDK sleep pose": [SLEEP_HEAD_POSE], "waiting (measured on the unit)": [pose_from_q(q) for q in R["waiting"]]}
    for e in ("mini-deep-sleep", "toc-toc-toc"):
        _, T, by = motions.load("emo:" + e)
        poses[e + " (library target)"] = [pose_from_q(q_from_pose(to_body_frame(t, b))) for t, b in zip(T, by)]
    print("clearance in mm, minimum over the frames (negative = the two shapes overlap); these poses are ones the robot is meant to take")
    for mn, spec in models.items():
        m = ConvexModel(*spec)
        print(f"  {mn}: " + ", ".join(f"{k} {min(m.distance(T) for T in v):.1f}" for k, v in poses.items()))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["head", "shell", "placement", "rest", "all"])
    a = ap.parse_args()
    for f in (head, shell, placement, rest) if a.what == "all" else ({"head": head, "shell": shell, "placement": placement, "rest": rest}[a.what],):
        print(f"\n== {f.__name__} ==")
        f()
