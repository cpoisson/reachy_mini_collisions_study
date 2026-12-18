"""Evaluate the 'lowest hull vertex above a shell plane' proposal and its convex-volume refinement
with the same harness as evaluate.py (mesh ground truth, independent calibration/test sets,
36,815 real-motion frames) plus the 13 labelled real-world moves, and test where contact happens.

Candidates (all from fit_plane.py):
  plane-32 / plane-70        lowest head-hull vertex height vs a horizontal plane (height calibrated)
  halfspace-32               head-hull vertices vs half-spaces of the 7 convex shell pieces
  gjk-32 / gjk-70            GJK distance reduced head hull vs the 7 shell pieces
  table-6D (reference)       experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz, multilinear
Usage: python plane_eval.py [--margin 5]"""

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
import time

import coal
import numpy as np

from common import BOUNDS, GroundTruth, pose_from_q, q_from_pose, to_body_frame
from envelope import HullFilter, TableEnvelope

ap = argparse.ArgumentParser()
ap.add_argument("--margin", type=float, default=5.0)
ap.add_argument("--n", type=int, default=20000)
a = ap.parse_args()
M = a.margin
gt = GroundTruth()
COL = 2  # mesh


def sample(seed, n):
    q = np.random.default_rng(seed).uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(n, 6))
    return q, np.array([gt(x) for x in q])


qc, Gc = sample(10, a.n)
qt, Gt = sample(11, a.n)
tr = np.load(f"{RES}/trajectories.npz")
qj, Gj = tr["q"], tr["gt"]

C = {
    "plane-32": HullFilter(f"{RES}/plane_head32.npz", "plane", 0.0, M),
    "plane-70": HullFilter(f"{RES}/plane_head70.npz", "plane", 0.0, M),
    "halfspace-32": HullFilter(f"{RES}/plane_head32.npz", "halfspace", 0.0, M),
    "gjk-32": HullFilter(f"{RES}/plane_head32.npz", "gjk", 0.0, M),
    "gjk-70": HullFilter(f"{RES}/plane_head70.npz", "gjk", 0.0, M),
    "table-6D": TableEnvelope(f"{RES}/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", M, 0.0, "linear"),
}


def pred(c, Q):
    return np.array([c.clearance(pose_from_q(q), 0.0) for q in Q])


def stats(p, G, delta):
    reach = G[:, 0] > 0
    d = G[:, COL] * 1e3
    uns, safe = reach & (d < M), reach & (d >= M)
    ps = (p - delta) >= M
    return dict(fs=float((ps & uns).sum() / max(uns.sum(), 1)), fu=float((~ps & safe).sum() / max(safe.sum(), 1)),
                fs_n=int((ps & uns).sum()))


# real labels (present poses of the played runs)
LAB = {"dying1": 1, "dance2": 1, "dance3": 1, "side_peekaboo": 1, "fear1": 1, "lonely1": 1, "curious1": 0,
       "amazed1": 0, "downcast1": 0, "welcoming2": 0, "relief1": 0, "waiting": 0, "proud3": 0}
RUNS = {}
for f in sorted(glob.glob(f"{ROOT}/data/played_2026-12-16/*.json")):
    n = os.path.basename(f)[:-5]
    fr = json.load(open(f))
    RUNS[n] = np.array([q_from_pose(to_body_frame(pose_from_q([d["head_pose"][k] for k in ("x", "y", "z", "roll", "pitch", "yaw")]),
                                                  d["body_yaw"])) for d in fr])

rep = {}
print(f"margin {M} mm, mesh ground truth. delta = calibrated offset (for plane: plane height in body frame, mm)")
print(f"{'candidate':13s} {'delta':>7s} | {'test FS':>7s} {'test FU':>7s} | {'motion FS':>9s} {'motion FU':>9s} | "
      f"{'labels ok':>9s}  wrong (calibrated on mesh)  | label-fitted: ok, delta range")
for name, c in C.items():
    pc = pred(c, qc)
    uns = (Gc[:, 0] > 0) & (Gc[:, COL] * 1e3 < M)
    delta = float(pc[uns].max() - M + 0.05)
    delta = max(delta, 0.0) if not name.startswith("plane") else delta
    st, sj = stats(pred(c, qt), Gt, delta), stats(pred(c, qj), Gj, delta)
    worst = {n: float(pred(c, Q).min()) for n, Q in RUNS.items()}  # min raw prediction per run
    ok = {n: ((worst[n] - delta) < M) == bool(LAB[n]) for n in LAB}
    # label-fitted delta: interval that separates hits (flag) and no-hits (pass), if any
    lo = max(worst[n] - M for n in LAB if not LAB[n])  # need worst-delta >= M for no-hits -> delta <= worst-M
    hi = min(worst[n] - M for n in LAB if LAB[n])  # need worst-delta < M for hits -> delta > worst-M
    # best achievable count over a delta sweep
    cand = sorted(set([worst[n] - M + e for n in LAB for e in (-0.01, 0.01)]))
    best = max(cand, key=lambda dd: sum(((worst[n] - dd) < M) == bool(LAB[n]) for n in LAB))
    nbest = sum(((worst[n] - best) < M) == bool(LAB[n]) for n in LAB)
    wrong = [n for n in LAB if not ok[n]]
    rep[name] = dict(delta=delta, test=st, motion=sj, labels_ok=sum(ok.values()), wrong=wrong, worst=worst,
                     label_fit_best=nbest, label_fit_delta=best, separable=bool(hi > -lo) if False else None)
    print(f"{name:13s} {delta:7.2f} | {st['fs']:7.2%} {st['fu']:7.2%} | {sj['fs']:9.2%} {sj['fu']:9.2%} | "
          f"{sum(ok.values()):5d}/13  {','.join(wrong) or '-':26s} | {nbest}/13 at delta {best:.1f}")

# cost (Mac, single thread); robot ~ x10-13 (see experiments/01_envelopes/results/bench_*.json)
print("\ncost (Mac median / p99 us):")
P = [pose_from_q(q) for q in qj[:5000]]
for name, c in C.items():
    ts = []
    for T in P:
        t0 = time.perf_counter_ns()
        c.clearance(T, 0.0)
        ts.append((time.perf_counter_ns() - t0) / 1e3)
    rep[name]["mac_us"] = [float(np.median(ts)), float(np.percentile(ts, 99))]
    print(f"  {name:13s} {np.median(ts):7.1f} / {np.percentile(ts, 99):7.1f}   robot est. ~{np.median(ts)*11:.0f} us")

# where does contact happen? nearest points / normals of the mesh model on labelled runs
print("\ncontact geometry at the worst frame of each run (mesh model):")
print("  shell piece top heights (body frame, mm):", [round(float(np.array(g.points()).dot(T[:3, :3].T)[:, 2].max() * 1e3 + T[2, 3] * 1e3)) for g, T in gt.mesh.shell])
req, res = coal.DistanceRequest(), coal.DistanceResult()
gh, Th = gt.mesh.head[0]
geo = {}
for n, Q in RUNS.items():
    d = np.array([gt.mesh(pose_from_q(q)) for q in Q])
    k = int(np.argmin(d))
    X = gt.mesh.head_in_body(pose_from_q(Q[k])) @ Th
    tH = coal.Transform3s(X[:3, :3], X[:3, 3])
    best = None
    for gs, Ts in gt.mesh.shell:
        res.clear()
        dd = coal.distance(gh, tH, gs, coal.Transform3s(Ts[:3, :3], Ts[:3, 3]), req, res)
        if best is None or dd < best[0]:
            best = (dd, np.array(res.getNearestPoint1()), np.array(res.getNearestPoint2()), np.array(res.normal), Ts, gs)
    dd, p1, p2, nrm, Ts, gs = best
    top = (np.array(gs.points()) @ Ts[:3, :3].T + Ts[:3, 3])[:, 2].max()
    Vh = (np.array(gh.points()) @ X[:3, :3].T + X[:3, 3])
    ang = float(np.degrees(np.arccos(min(1.0, abs(nrm[2]) / (np.linalg.norm(nrm) + 1e-12)))))
    lowest = Vh[:, 2].min()
    geo[n] = dict(d=float(dd * 1e3), shell_pt_below_top_mm=float((top - p2[2]) * 1e3), shell_pt_r_mm=float(np.hypot(*p2[:2]) * 1e3),
                  normal_from_vertical_deg=ang, head_pt_above_lowest_mm=float((p1[2] - lowest) * 1e3))
    print(f"  {n:14s} {'HIT ' if LAB[n] else 'no  '} d {dd*1e3:6.1f} mm | shell point {geo[n]['shell_pt_below_top_mm']:5.1f} mm below its rim top, "
          f"r {geo[n]['shell_pt_r_mm']:4.0f} mm | normal {ang:4.0f} deg from vertical | head point {geo[n]['head_pt_above_lowest_mm']:5.1f} mm above head's lowest vertex")
rep["_contact_geometry"] = geo
json.dump(rep, open(f"{RES}/plane_eval_m{M:g}.json", "w"), indent=1)
