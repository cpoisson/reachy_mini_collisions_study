"""Conversation-app v1.3.1 speech gestures (PR #614): 22 labels from
HuggingFaceM4/reachy-gestures gesture_labels.json + fillers understanding2 / thoughtful2.
Each one is played for <= 3 s (eased stop, approximated here as a hard cut at 3 s) and
composed onto the tracking anchor (translations add, rotations multiply: R = R_anchor @ R_emo,
an assumption based on the app audit), then speech wobble can stack on top.

Per gesture and anchor: min mesh/simple clearance over the first 3 s, t@min, pose@min,
mesh-table flag, and the worst-case wobble stack on the 5 lowest frames.
Usage: python gestures_eval.py [--margin 3]"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse
import itertools
import json

import numpy as np
from reachy_mini.utils import create_head_pose
from reachy_mini.utils.interpolation import compose_world_offset

import motions
from common import GroundTruth, q_from_pose, to_body_frame
from envelope import TableEnvelope

LABELS = ["success1", "laughing2", "grateful1", "loving1", "surprised1", "amazed1", "downcast1", "fear1",
          "disgusted1", "irritated1", "rage1", "no1", "yes1", "understanding2", "thoughtful2", "uncertain1",
          "welcoming2", "helpful1", "relief1", "calming1", "resigned1", "success2"]
ANCHORS = {"neutral": (0, 0, 0, 0, 0, 0), "face down-left": (0, 0, 0, 0, 10, 20), "face down-right": (0, 0, 0, 0, 10, -20)}
W = [6.75e-3, 5.625e-3, 3.375e-3, np.deg2rad(3.375), np.deg2rad(6.75), np.deg2rad(11.25)]
CORNERS = list(itertools.product(*[[-v, v] for v in W]))

ap = argparse.ArgumentParser()
ap.add_argument("--margin", type=float, default=3.0)
ap.add_argument("--table", default=f"{RES}/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz")
a = ap.parse_args()
gt = GroundTruth()
tab = TableEnvelope(a.table, a.margin, 0.59, "linear")
res = {}
print(f"margin {a.margin} mm, first 3 s of each gesture, clearances in mm")
print(f"{'gesture':15s} {'anchor':15s} {'mesh':>6s} {'simple':>6s} {'t@min':>5s} {'pose@min x,y,z mm / r,p,relyaw deg':>36s} "
      f"{'table':>6s} {'flag':>5s} {'+wobble':>7s}")
for g in LABELS:
    t, T, by = motions.load("emo:" + g)
    m = t <= 3.0
    t, T, by = t[m], T[m], by[m]
    for an, (x, y, z, r, p, yw) in ANCHORS.items():
        A = create_head_pose(x, y, z, r, p, yw, degrees=True, mm=True)
        TT = np.array([np.r_[np.c_[A[:3, :3] @ M[:3, :3], A[:3, 3] + M[:3, 3]], [[0, 0, 0, 1]]] for M in T])
        Q = np.array([q_from_pose(to_body_frame(M, b)) for M, b in zip(TT, by)])
        G = np.array([gt(q) for q in Q]) * [1, 1e3, 1e3]
        k = int(np.argmin(G[:, 2]))
        tp = np.array([tab.clearance(M, b) for M, b in zip(TT, by)])
        wob = np.inf
        for i in np.argsort(G[:, 2])[:5]:
            for c in CORNERS:
                Tw = compose_world_offset(TT[i], create_head_pose(*c, degrees=False, mm=False))
                wob = min(wob, gt(q_from_pose(to_body_frame(Tw, by[i])))[2] * 1e3)
        q = Q[k]
        pose = f"{q[0]*1e3:4.0f},{q[1]*1e3:4.0f},{q[2]*1e3:4.0f} / {np.rad2deg(q[3]):4.0f},{np.rad2deg(q[4]):4.0f},{np.rad2deg(q[5]):4.0f}"
        flag = G[:, 2].min() < a.margin
        print(f"{g:15s} {an:15s} {G[k,2]:6.1f} {G[:,1].min():6.1f} {t[k]:5.2f} {pose:>36s} {tp.min():6.1f} "
              f"{'FLAG' if flag else '-':>5s} {wob:7.1f}")
        res[f"{g}|{an}"] = dict(mesh_min=float(G[k, 2]), simple_min=float(G[:, 1].min()), t=float(t[k]), q=q.tolist(),
                                table_min=float(tp.min()), table_flag=bool(tp.min() < a.margin), mesh_flag=bool(flag),
                                wobble_mesh_min=float(wob), max_abs_roll=float(np.rad2deg(np.abs(Q[:, 3]).max())),
                                min_z_mm=float(Q[:, 2].min() * 1e3))
json.dump(res, open(f"{RES}/gestures.json", "w"), indent=1)
neu = {k.split("|")[0]: v for k, v in res.items() if k.endswith("|neutral")}
print("\nneutral anchor: flagged by mesh:", [k for k, v in neu.items() if v["mesh_flag"]])
print("flagged only with wobble:", [k for k, v in neu.items() if not v["mesh_flag"] and v["wobble_mesh_min"] < a.margin])
print("table false-safe (mesh flags, table passes):", [k for k, v in res.items() if v["mesh_flag"] and not v["table_flag"]])
