"""Cheap rim-lip rod test (reachy_collision.rod_lip) against the capsule models and the operator's labels.

* Geometry: centre-line distance of each rod to the lip table vs to Pollen's full visual shell mesh (coal,
  experiments/06_rods/rods_scene.py), on the library targets; classification at the calibrated radius (4.4 mm).
* Labels (predicted measured pose from the logged joint targets, and measured pose): the lip model at
  4.4 mm, and the nominal capsule model (reachy_collision.rod_shell on rim60: 2.5 mm shaft, 6 mm sockets).
* Cost per call (Mac, Python), and the y amplitude of dying1 / side_peekaboo with filter v2 with and
  without the rod step.

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rod_lip_eval.py      # writes experiments/06_rods/results/rod_lip_eval.{json,txt}
"""

from __future__ import annotations

import glob
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/05_filter_v2"))

R_EFF = 4.4
LABELLED = {  # move -> rod hit (operator, 2026-12-17)
    "side_to_side_sway": True, "dance2": True, "curious1": False, "downcast1": False, "proud3": False,
}


def _scene():
    from rods_scene import Scene

    return Scene()


def library_job(name):
    import coal

    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.moves import load_move
    from reachy_collision.rod_lip import RodLip
    from reachy_collision.rods import Capsule

    S, L, kin = _scene(), RodLip(), Kinematics()
    move = load_move(name)
    rows = []
    for H, by in zip(move.head[::2], move.body_yaw[::2]):
        j = kin.ik(H, float(by))
        if not np.all(np.isfinite(j)):
            continue
        T = world_to_body(H, float(j[0]))
        cen, _, _, _ = L.per_rod(T, j[1:])
        low, top, _ = S.rods.ends(T, j[1:])
        for i in range(6):
            if cen[i] > 12:
                continue
            g, tf = S._shape(Capsule("r", i + 1, low[i], top[i], 1e-6))
            S._res.clear()
            d = coal.distance(g, tf, S.shell, S._I, S._req, S._res) * 1e3
            rows.append((float(cen[i]), float(d)))
    return name, rows


def label_job(path):
    from reachy_collision.rod_lip import RodLip
    from reachy_collision.rod_shell import RodShell
    from v2_calibrate import live_frames

    fr = live_frames(path)
    if fr is None:
        return path, None
    L, C = RodLip(), RodShell("rim60")
    out = {}
    for which, frames in zip(("measured", "predicted"), fr):
        lip = [L.clearance_mm(T) for T in frames]
        cap = [C.clearance_mm(T, cutoff_mm=15.0) for T in frames]
        out[which] = {"lip_mm": float(np.min(lip)), "capsule_mm": float(np.min(cap))}
    return path, out


def amplitude_job(args):
    name, rods = args
    from reachy_collision.filter_v2 import FilterV2, V2Config
    from reachy_collision.frames import xyzrpy_from_pose
    from reachy_collision.moves import load_move

    move = load_move(name)
    f = FilterV2(V2Config(rods=rods))
    ticks = f.run(move.head, move.body_yaw, name)
    y_req = np.array([xyzrpy_from_pose(t.request_body_pose)[1] for t in ticks])
    y_out = np.array([xyzrpy_from_pose(t.body_pose)[1] for t in ticks])
    return name, rods, float(np.ptp(y_out) / np.ptp(y_req))


def main():
    from reachy_collision.moves import dance_names, emotion_names

    out = {"radius_mm": R_EFF}
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        lib = list(ex.map(library_job, emotion_names() + dance_names()))
        logs = [p for p in sorted(glob.glob(str(ROOT / "logs/ui/*_o[nf]*.jsonl")))
                if os.path.basename(p)[16:].rsplit("_", 1)[0] in LABELLED]
        lab = list(ex.map(label_job, logs))
        amp = list(ex.map(amplitude_job, [(m, r) for m in ("dying1", "side_peekaboo", "side_to_side_sway")
                                          for r in (False, True)]))
    rows = np.array([r for _, rr in lib for r in rr])
    lip, mesh = rows[:, 0], rows[:, 1]
    near = mesh < 8
    err = lip[near] - mesh[near]
    fs = int(np.sum((lip >= R_EFF) & (mesh < R_EFF)))
    fu = int(np.sum((lip < R_EFF) & (mesh >= R_EFF)))
    flagged = int(np.sum(mesh < R_EFF))
    out["library"] = {"rod_frames_within_12mm": int(len(rows)), "lip_minus_mesh_mm_where_mesh_lt_8":
                      {"mean": float(err.mean()), "min": float(err.min()), "max": float(err.max()),
                       "p95": float(np.percentile(err, 95))},
                      "flagged_by_mesh": flagged, "false_safe": fs, "false_unsafe": fu,
                      "moves_flagged_mesh": sorted({n for n, rr in lib if any(m < R_EFF for _, m in rr)}),
                      "moves_flagged_lip": sorted({n for n, rr in lib if any(c < R_EFF for c, _ in rr)})}
    per_run = {}
    for path, o in lab:
        if o is None:
            continue
        base = os.path.basename(path)[:-6]
        per_run[base] = o
    out["labelled_runs"] = per_run
    out["y_amplitude"] = {f"{n} rods={r}": a for n, r, a in amp}
    # cost per call
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.moves import load_move
    from reachy_collision.rod_lip import RodLip
    from reachy_collision.rod_shell import RodShell
    from reachy_collision.frames import world_to_body

    m = load_move("side_to_side_sway")
    kin = Kinematics()
    poses = []
    for H, by in zip(m.head[::5], m.body_yaw[::5]):
        j = kin.ik(H, float(by))
        poses.append((world_to_body(H, float(j[0])), j[1:]))
    L, C = RodLip(), RodShell("rim60")
    t = time.perf_counter()
    for T, q in poses:
        L.clearance(T, q)
    lip_us = (time.perf_counter() - t) / len(poses) * 1e6
    t = time.perf_counter()
    for T, q in poses:
        C.clearance(T, q, cutoff_mm=15.0)
    cap_us = (time.perf_counter() - t) / len(poses) * 1e6
    out["cost_us_per_pose"] = {"lip": lip_us, "capsule_rim60": cap_us}
    lines = [f"Rim-lip rod test vs capsule models (effective radius {R_EFF} mm)",
             f"library: {len(rows)} rod-frames within 12 mm; lip - mesh centre-line where mesh < 8 mm: "
             f"mean {err.mean():.2f}, min {err.min():.2f}, max {err.max():.2f} mm",
             f"library at {R_EFF} mm: flagged by the mesh capsule {flagged}, false-safe {fs}, false-unsafe {fu}; "
             f"moves flagged mesh {len(out['library']['moves_flagged_mesh'])}, lip {len(out['library']['moves_flagged_lip'])}",
             "labelled runs: min clearance [mm] lip (4.4 mm) / nominal capsule (rim60, 2.5 mm shaft, 6 mm sockets)"]
    for base, o in per_run.items():
        mv = base[16:].rsplit("_", 1)[0]
        hit = "rod hit" if LABELLED[mv] and (base.endswith("_off") or mv == "dance2") else "no hit"
        if mv == "side_to_side_sway" and base.endswith("_on"):
            hit = "unlabelled"
        lines.append(f"  {base:40s} {hit:10s} predicted {o['predicted']['lip_mm']:6.2f} / {o['predicted']['capsule_mm']:6.2f}"
                     f"   measured {o['measured']['lip_mm']:6.2f} / {o['measured']['capsule_mm']:6.2f}")
    lines.append("y amplitude ratio with filter v2, rods off / on: " + ", ".join(
        f"{n} {out['y_amplitude'][f'{n} rods=False']:.2f} / {out['y_amplitude'][f'{n} rods=True']:.2f}"
        for n in ("dying1", "side_peekaboo", "side_to_side_sway")))
    lines.append(f"cost per pose (Mac, Python, IK given): lip {lip_us:.0f} us, capsule rim60 {cap_us:.0f} us")
    (ROOT / "experiments/06_rods/results/rod_lip_eval.json").write_text(json.dumps(out, indent=1) + "\n")
    (ROOT / "experiments/06_rods/results/rod_lip_eval.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
