"""Accuracy of the candidates vs ground truth (per collision model).

* random poses (calibration set + independent test set) in the BOUNDS box,
* real motion: every frame of all emotions + dances (experiments/01_envelopes/results/trajectories.npz),
* named suspect moves (user-reported contacts + candidates), with the 0.6 s entry
  blend and a worst-case speech-wobble stack.
GT unsafe := reachable and d_model < MARGIN (3 mm). Unreachable poses are caught by
the analytical IK that already runs every tick, so they are excluded from the
collision confusion matrix (reported separately).
Each candidate gets an extra safety offset delta >= 0 calibrated on the calibration
set so that it has zero false-safe there; the test sets are independent.
Usage: python evaluate.py [--model simple|mesh] [--table experiments/01_envelopes/results/table_...npz]"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse
import glob
import itertools
import json

import numpy as np

import motions
from common import BOUNDS, GroundTruth, pose_from_q, q_from_pose, to_body_frame
from envelope import CapsuleProxy, TableEnvelope

ap = argparse.ArgumentParser()
ap.add_argument("--margin", type=float, default=3.0)
ap.add_argument("--model", default="simple")
ap.add_argument("--table", default=None, help="table used for the suspects report")
ap.add_argument("--n", type=int, default=20000)
ap.add_argument("--only", default="", help="substring filter on table files")
a = ap.parse_args()
MARGIN = a.margin
col = {"simple": 1, "mesh": 2}[a.model]
gt = GroundTruth()


def sample(seed, n):
    q = np.random.default_rng(seed).uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(n, 6))
    G = np.array([gt(x) for x in q])
    return q, G


qc, Gc = sample(10, a.n)
qt, Gt = sample(11, a.n)
tr = np.load(f"{RES}/trajectories.npz")
qj, Gj = tr["q"], tr["gt"]

cands = {}
for f in sorted(f for f in glob.glob(f"{RES}/table_{a.model}_*.npz") if a.only in f):
    for mode in ["linear", "cellmin"]:
        cands[f"table {f.split('table_')[1][:-4]} {mode}"] = TableEnvelope(f, MARGIN, 0.0, mode)
cands["proxy capsule+spheres"] = CapsuleProxy(f"{RES}/proxy_{a.model}.npz", MARGIN)


def predict(c, Q):
    return np.array([c.clearance(pose_from_q(q), 0.0) for q in Q])


def stats(pred, G, delta):
    reach = G[:, 0].astype(bool)
    d = G[:, col] * 1e3
    unsafe = reach & (d < MARGIN)
    safe = reach & ~unsafe
    ps = (pred - delta) >= MARGIN
    fs = ps & unsafe
    return dict(fs=fs.sum() / max(unsafe.sum(), 1), fu=(~ps & safe).sum() / max(safe.sum(), 1),
                fs_n=int(fs.sum()), worst_fs_mm=float(d[fs].min()) if fs.any() else None,
                n_unsafe=int(unsafe.sum()), n_safe=int(safe.sum()))


report = {}
print(f"model={a.model}  margin={MARGIN} mm  GT unsafe/reachable: test {np.mean(Gt[Gt[:,0]>0, col]*1e3<MARGIN):.1%}, "
      f"motion {np.mean(Gj[Gj[:,0]>0, col]*1e3<MARGIN):.1%}; unreachable frames in motion {np.mean(Gj[:,0]==0):.1%}")
print(f"{'candidate':44s} {'delta':>6s} | {'test FS':>8s} {'test FU':>8s} | {'motion FS':>9s} {'motion FU':>9s} {'worst FS d':>10s} | {'raw FS(d=0)':>10s}")
for name, c in cands.items():
    pc = predict(c, qc)
    reach = Gc[:, 0].astype(bool)
    unsafe = reach & (Gc[:, col] * 1e3 < MARGIN)
    delta = max(0.0, float(pc[unsafe].max() - MARGIN + 0.05)) if unsafe.any() else 0.0
    pt, pj = predict(c, qt), predict(c, qj)
    st, sj, s0 = stats(pt, Gt, delta), stats(pj, Gj, delta), stats(pj, Gj, 0.0)
    report[name] = dict(delta=delta, test=st, motion=sj, motion_raw=s0)
    w = f"{sj['worst_fs_mm']:.1f}" if sj["worst_fs_mm"] is not None else "-"
    print(f"{name:44s} {delta:6.2f} | {st['fs']:8.2%} {st['fu']:8.2%} | {sj['fs']:9.2%} {sj['fu']:9.2%} {w:>10s} | {s0['fs']:10.2%}")
json.dump(report, open(f"{RES}/accuracy_{a.model}_m{MARGIN:g}{'_' + a.only if a.only else ''}.json", "w"), indent=1)

# ------------------------------------------------------------------ suspects
tbl_path = a.table or f"{RES}/table_{a.model}_z-roll-pitch-yaw_5-5-5-5.npz"
tname = f"table {tbl_path.split('table_')[1][:-4]} linear"
tab = TableEnvelope(tbl_path, MARGIN, report[tname]["delta"], "linear")
prx = CapsuleProxy(f"{RES}/proxy_{a.model}.npz", MARGIN, report["proxy capsule+spheres"]["delta"])
W = dict(x=6.75e-3, y=5.625e-3, z=3.375e-3, roll=np.deg2rad(3.375), pitch=np.deg2rad(6.75), yaw=np.deg2rad(11.25))
corners = np.array(list(itertools.product(*[[-v, v] for v in W.values()])))  # worst-case wobble (SWAY_MASTER x A)
print(f"\nSuspects ({a.model} model, table={tname} delta={tab.delta:.2f}, proxy delta={prx.delta:.2f}); "
      f"t<0 = 0.6 s entry blend from neutral")
print(f"{'motion':24s} {'dur':>4s} {'min d':>6s} {'t@min':>6s} {'pose@min x,y,z mm / r,p,y deg':>34s} {'unsafe':>6s} {'unreach':>7s} "
      f"{'tbl flags':>9s} {'prx flags':>9s} {'tbl minpred':>11s} {'+wobble min d':>13s}")
sus = {}
for n in motions.SUSPECTS:
    t, T, by = motions.with_entry_blend(*motions.load(n))
    Q = np.array([q_from_pose(to_body_frame(M, b)) for M, b in zip(T, by)])
    G = np.array([gt(q) for q in Q])
    d = G[:, col] * 1e3
    k = int(np.argmin(d))
    unsafe = (G[:, 0] > 0) & (d < MARGIN)
    pt_ = np.array([tab.clearance(M, b) for M, b in zip(T, by)])
    pp_ = np.array([prx.clearance(M, b) for M, b in zip(T, by)])
    ft, fp = (pt_ < MARGIN), (pp_ < MARGIN)
    # worst-case wobble stacked on the 5 lowest-clearance frames
    from reachy_mini.utils import create_head_pose
    from reachy_mini.utils.interpolation import compose_world_offset

    wob = np.inf
    for i in np.argsort(d)[:5]:
        for cvec in corners:
            Tw = compose_world_offset(T[i], create_head_pose(*cvec, degrees=False, mm=False))
            wob = min(wob, gt(q_from_pose(to_body_frame(Tw, by[i])))[col] * 1e3)
    qk = Q[k]
    pose = f"{qk[0]*1e3:5.0f},{qk[1]*1e3:4.0f},{qk[2]*1e3:4.0f} / {np.rad2deg(qk[3]):4.0f},{np.rad2deg(qk[4]):4.0f},{np.rad2deg(qk[5]):4.0f}"
    tf = f"{np.sum(ft & unsafe)}/{unsafe.sum()}"
    pf = f"{np.sum(fp & unsafe)}/{unsafe.sum()}"
    print(f"{n:24s} {t[-1]:4.1f} {d[k]:6.1f} {t[k]:6.2f} {pose:>34s} {unsafe.mean():6.0%} {np.mean(G[:,0]==0):7.0%} "
          f"{tf:>9s} {pf:>9s} {pt_.min():11.1f} {wob:13.1f}")
    sus[n] = dict(min_d_mm=float(d[k]), t_min=float(t[k]), q_min=qk.tolist(), frac_unsafe=float(unsafe.mean()),
                  unreachable=float(np.mean(G[:, 0] == 0)), table_flagged=int(np.sum(ft & unsafe)),
                  proxy_flagged=int(np.sum(fp & unsafe)), n_unsafe=int(unsafe.sum()),
                  table_extra_flags=int(np.sum(ft & ~unsafe)), wobble_min_d_mm=float(wob),
                  first_unsafe_t=float(t[np.argmax(unsafe)]) if unsafe.any() else None,
                  first_table_flag_t=float(t[np.argmax(ft)]) if ft.any() else None)
json.dump(sus, open(f"{RES}/suspects_{a.model}_m{MARGIN:g}{'_' + a.only if a.only else ''}.json", "w"), indent=1)
