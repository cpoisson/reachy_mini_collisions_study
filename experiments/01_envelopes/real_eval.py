"""Physical ground truth: moves played at normal speed on the robot, contact labelled by an observer
(data/played_2026-12-16, recorded by its play.py at ~25 Hz).

For every recorded frame: present head pose -> pose relative to the rotating body -> simple/mesh
clearance + 6D table prediction. Reports per move the worst frame (min mesh clearance), the
clearance at the max-|roll| and min-z frames, and whether each model/candidate flags the move
(min clearance < MARGIN). Present-vs-target joint error is printed only as a secondary hint.
Usage: python real_eval.py [--margin 3]"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse
import glob
import json
import os

import numpy as np

from common import GroundTruth, pose_from_q, q_from_pose, to_body_frame
from envelope import TableEnvelope

LABEL = {"dying1": "HEAVY hit", "dance2": "hit", "dance3": "hit", "side_peekaboo": "slight hit", "fear1": "hit", "lonely1": "hit",
         "curious1": "no hit", "amazed1": "no hit", "downcast1": "no hit", "welcoming2": "no hit", "relief1": "no hit",
         "waiting": "no hit", "proud3": "no hit"}
ap = argparse.ArgumentParser()
ap.add_argument("--margin", type=float, default=3.0)
ap.add_argument("--dir", default=f"{ROOT}/data/played_2026-12-16")
ap.add_argument("--mesh-table", default=f"{RES}/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz")
ap.add_argument("--mesh-delta", type=float, default=0.59, help="table safety offset from evaluate.py calibration")
a = ap.parse_args()
gt = GroundTruth()
ap2 = {"simple": f"{RES}/table_simple_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz",
       "mesh": a.mesh_table}
tabs = {m: TableEnvelope(p, a.margin, {"simple": 0.14, "mesh": a.mesh_delta}[m], "linear") for m, p in ap2.items()}


def target_body_yaw(d):
    """Commanded body yaw of a recorded frame, or NaN when it was not recorded."""
    if d.get("target_body_yaw") is not None:
        return float(d["target_body_yaw"])
    j = d.get("target_head_joints")
    return float(j[0]) if j else float("nan")


def q_of(p):
    return np.array([p["x"], p["y"], p["z"], p["roll"], p["pitch"], p["yaw"]])


def fmt(q):
    return (f"x{q[0]*1e3:+4.0f} y{q[1]*1e3:+4.0f} z{q[2]*1e3:+4.0f} r{np.rad2deg(q[3]):+4.0f} "
            f"p{np.rad2deg(q[4]):+4.0f} relyaw{np.rad2deg(q[5]):+4.0f}")


out = {}
print(f"margin {a.margin} mm; clearances in mm (simple / mesh); rel pose = present head pose in the rotating body frame")
for f in sorted(glob.glob(os.path.join(a.dir, "*.json"))):
    name = os.path.basename(f)[:-5]
    fr = json.load(open(f))
    Q = np.array([q_from_pose(to_body_frame(pose_from_q(q_of(d["head_pose"])), d["body_yaw"])) for d in fr])
    # Target side. The recorder did not capture target_body_yaw (null in every frame). The body yaw the
    # daemon actually commanded is the first IK output, target_head_joints[0] (joint yaw_body; the IK
    # returns [body_yaw, stewart_1..6]). Frames without it, or without a target pose, are marked missing
    # and left out; the measured body yaw is never substituted.
    tby = np.array([target_body_yaw(d) for d in fr])
    has_t = np.array([d.get("target_head_pose") is not None for d in fr]) & np.isfinite(tby)
    n_missing = int((~has_t).sum())
    QT = np.array([q_from_pose(to_body_frame(pose_from_q(q_of(d["target_head_pose"])), b))
                   for d, b, ok in zip(fr, tby, has_t) if ok])
    # the previous (wrong) convention, kept only to show how much it changed the numbers
    QT_old = np.array([q_from_pose(to_body_frame(pose_from_q(q_of(d["target_head_pose"])), d["body_yaw"]))
                       for d in fr if d.get("target_head_pose")])
    G = np.array([gt(q) for q in Q]) * [1, 1e3, 1e3]
    GT_ = np.array([gt(q) for q in QT]) * [1, 1e3, 1e3] if len(QT) else np.full((1, 3), np.nan)
    GTo = np.array([gt(q) for q in QT_old]) * [1, 1e3, 1e3] if len(QT_old) else np.full((1, 3), np.nan)
    kt = int(np.nanargmin(GT_[:, 2])) if len(QT) else 0
    tp = {m: np.array([t.clearance(pose_from_q(q), 0.0) for q in Q]) for m, t in tabs.items()}
    jerr = [np.rad2deg(max(abs(x - y) for x, y in zip(d["head_joints"][1:], d["target_head_joints"][1:])))
            for d in fr if d.get("target_head_joints") and d.get("head_joints")]
    k = int(np.argmin(G[:, 2]))
    kr = int(np.argmax(np.abs(Q[:, 3])))
    kz = int(np.argmin(Q[:, 2]))
    flag = {m: bool(G[:, c].min() < a.margin) for m, c in (("simple", 1), ("mesh", 2))}
    flag.update({f"table_{m}": bool(tp[m].min() < a.margin) for m in tabs})
    hit = LABEL.get(name, "?") != "no hit"
    print(f"\n{name:14s} [{LABEL.get(name,'?')}]  {len(fr)} frames")
    print(f"  worst (mesh) frame t={fr[k]['t']-fr[0]['t']:5.2f}s {fmt(Q[k])}  simple {G[k,1]:6.1f}  mesh {G[k,2]:6.1f}  "
          f"table_mesh {tp['mesh'][k]:6.1f}")
    print(f"  max |roll|  frame          {fmt(Q[kr])}  simple {G[kr,1]:6.1f}  mesh {G[kr,2]:6.1f}")
    print(f"  min z       frame          {fmt(Q[kz])}  simple {G[kz,1]:6.1f}  mesh {G[kz,2]:6.1f}")
    print(f"  targets (commanded, body yaw from target_head_joints[0]; {n_missing} frames missing): "
          f"min simple {GT_[:,1].min():6.1f}  mesh {GT_[:,2].min():6.1f} at {fmt(QT[kt]) if len(QT) else '-'}; "
          f"with the old measured-yaw substitution: mesh {GTo[:,2].min():6.1f}")
    print(f"  measured: "
          f"frames mesh<margin {np.mean(G[:,2]<a.margin):.0%}; max |rel yaw| {np.rad2deg(np.abs(Q[:,5]).max()):.0f} deg; "
          f"max joint track err {max(jerr) if jerr else float('nan'):.1f} deg (secondary)")
    ok = {m: (v == hit) for m, v in flag.items()}
    print("  flags: " + "  ".join(f"{m}={'FLAG' if v else 'pass'}({'ok' if ok[m] else 'WRONG'})" for m, v in flag.items()))
    out[name] = dict(label=LABEL.get(name), worst_mesh_mm=float(G[k, 2]), worst_simple_mm=float(G[:, 1].min()),
                     worst_q=Q[k].tolist(), mesh_at_max_roll=float(G[kr, 2]), mesh_at_min_z=float(G[kz, 2]),
                     target_min_mesh=float(GT_[:, 2].min()), target_min_simple=float(GT_[:, 1].min()),
                     target_frames=int(len(QT)), target_frames_missing=n_missing,
                     target_min_mesh_old_measured_yaw=float(GTo[:, 2].min()),
                     target_max_abs_body_yaw_deg=float(np.rad2deg(np.nanmax(np.abs(tby)))),
                     flags=flag, correct=ok,
                     max_joint_err_deg=float(max(jerr)) if jerr else None)
json.dump(out, open(f"{RES}/real_eval_m{a.margin:g}.json", "w"), indent=1)
print("\nsummary (margin %.1f mm): move, label, worst simple / mesh clearance, verdicts" % a.margin)
for n, o in out.items():
    print(f"  {n:14s} {o['label']:10s} simple {o['worst_simple_mm']:6.1f}  mesh {o['worst_mesh_mm']:6.1f}  "
          + " ".join(f"{m}:{'ok' if v else 'WRONG'}" for m, v in o['correct'].items()))
for m in ("simple", "mesh", "table_simple", "table_mesh"):
    print(f"  {m:13s} correct on {sum(o['correct'][m] for o in out.values())}/{len(out)} labelled moves")
hits = [o["worst_mesh_mm"] for o in out.values() if o["label"] != "no hit"]
nos = [o["worst_mesh_mm"] for o in out.values() if o["label"] == "no hit"]
print(f"  mesh separation: max over hits {max(hits):.1f} mm, min over no-hits {min(nos):.1f} mm")
print("\ntarget side (commanded poses, body yaw reconstructed from target_head_joints[0]), mesh clearance [mm]:")
print(f"  {'move':14s} {'label':10s} {'target':>7s} {'old':>7s} {'measured':>8s}  missing")
for n, o in out.items():
    print(f"  {n:14s} {o['label']:10s} {o['target_min_mesh']:7.1f} {o['target_min_mesh_old_measured_yaw']:7.1f} "
          f"{o['worst_mesh_mm']:8.1f}  {o['target_frames_missing']}")
th = [o["target_min_mesh"] for o in out.values() if o["label"] != "no hit"]
tn = [o["target_min_mesh"] for o in out.values() if o["label"] == "no hit"]
print(f"  target separation: max over hits {max(th):.1f} mm, min over no-hits {min(tn):.1f} mm")
