"""Real-motion test set: all emotions (HF dataset) + all dances, sampled at 50 Hz,
converted to head poses relative to the rotating body, with ground truth.

Emotions: pollen-robotics/reachy-mini-emotions-library (JSON, head 4x4 + body_yaw).
Dances: reachy_mini_dances_library.AVAILABLE_MOVES (procedural, body_yaw = 0).
Output: experiments/01_envelopes/results/trajectories.npz (q, name index, gt columns)."""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import glob
import json
import os

import numpy as np
from reachy_mini.utils import create_head_pose
from reachy_mini_dances_library.collection.dance import AVAILABLE_MOVES
from reachy_mini_dances_library.dance_move import DanceMove

import motions
from common import GroundTruth, pose_from_q, q_from_pose, to_body_frame

DT = 0.02
# convention check: create_head_pose == pose_from_q
qt = np.array([0.01, -0.02, 0.005, 0.3, -0.2, 0.5])
assert np.allclose(create_head_pose(*qt, degrees=False, mm=False), pose_from_q(qt), atol=1e-9)

edir = motions.emotions_dir()  # pinned dataset revision, or $EMO_DIR
names, Q = [], []
for f in sorted(glob.glob(os.path.join(edir, "*.json"))):
    d = json.load(open(f))
    if "set_target_data" not in d:
        continue
    t = np.array(d["time"])
    ts = np.arange(t[0], t[-1], DT)
    # resample by nearest previous keyframe (recordings are ~30-100 Hz already)
    idx = np.clip(np.searchsorted(t, ts), 0, len(t) - 1)
    for i in idx:
        s = d["set_target_data"][i]
        T = to_body_frame(np.array(s["head"]), float(s.get("body_yaw", 0.0)))
        Q.append(q_from_pose(T))
        names.append("emo:" + os.path.basename(f)[:-5])
for name in AVAILABLE_MOVES:
    mv = DanceMove(name)
    for k in range(4):  # 4 durations of the move
        for t in np.arange(0, mv.duration, DT):
            T, _, by = mv.evaluate(t)
            Q.append(q_from_pose(to_body_frame(T, by)))
            names.append("dance:" + name)

Q = np.array(Q)
gt = GroundTruth()
G = np.array([gt(q) for q in Q])
uniq, nid = np.unique(names, return_inverse=True)
np.savez(f"{RES}/trajectories.npz", q=Q, nid=nid, names=uniq, gt=G)
print(f"{len(Q)} samples, {len(uniq)} motions")
print("ranges (x,y,z mm; r,p,y deg):")
for k, lab in enumerate(["x", "y", "z", "roll", "pitch", "yaw"]):
    v = Q[:, k] * (1e3 if k < 3 else 180 / np.pi)
    print(f"  {lab:5s} min {v.min():7.1f}  p1 {np.percentile(v,1):7.1f}  p99 {np.percentile(v,99):7.1f}  max {v.max():7.1f}")
reach, ds, dm = G[:, 0].astype(bool), G[:, 1], G[:, 2]
print(f"unreachable {np.mean(~reach):.2%}; d_simple<3mm {np.mean(ds<.003):.2%}; d_mesh<3mm {np.mean(dm<.003):.2%}")
print("min clearance per motion (simple / mesh, mm), lowest 15:")
order = np.argsort([ds[nid == i].min() for i in range(len(uniq))])
for i in order[:15]:
    print(f"  {uniq[i]:28s} {1e3*ds[nid==i].min():6.1f} {1e3*dm[nid==i].min():6.1f}  unreach {np.mean(~reach[nid==i]):.0%}")
for n in ["emo:waiting", "emo:curious1", "dance:side_peekaboo"]:
    i = list(uniq).index(n)
    print(f"  {n:28s} {1e3*ds[nid==i].min():6.1f} {1e3*dm[nid==i].min():6.1f}")
