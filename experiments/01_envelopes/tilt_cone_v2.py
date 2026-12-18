"""Closed-form tilt cones fitted on the mesh model, with x / y / yaw terms. Can a cone pass the hard gate?

Tilt = angle between the head z axis and the body z axis; direction phi = azimuth of the head z-axis tip in the
body frame (0 = head down / pitch > 0, 90 = roll < 0), as in tilt_cone.py. All variants flag a pose when
    tilt > theta_max(pose) - delta
Variants (theta_max in degrees):
  v0  table      theta_max(phi, z) measured on the mesh at x = y = yaw = 0 (tilt_cone.py procedure, 5 mm margin)
  a   table+xy   v0 + linear terms in x, y:      [x, x cos phi, x sin phi, y, y cos phi, y sin phi]
  b   table+xyw  a  + yaw terms:                 [w, w cos phi, w sin phi, |w|, |w| cos phi, |w| sin phi]
  d   table+rich b terms, each also multiplied by z, plus squares and cross terms of x, y, yaw (an upper bound on
                 what a small closed form can do; 30 coefficients)
  c   ellipse    per z level, the allowed tilt vectors (theta cos phi, theta sin phi) form an ellipse with
                 centre (cx, 0) and semi-axes (ax, ay) (3 parameters per level, linear in z between levels),
                 plus the b terms refitted on that base
Fit: least squares on the boundary tilt theta*(phi; x, y, z, yaw) found by bisection on the mesh model for random
poses (training set). Offsets:
  delta_cal    smallest delta with zero false-safe on an independent random calibration set (20,000 poses)
  delta_label  smallest delta that flags all 6 recorded hits (measured poses)
  delta_lib    smallest delta that misses no library frame under the margin (in-sample, optimistic for the cone)
Reported per variant and offset: labels right out of 13, missed hits, false-unsafe and missed share on the 36,815
library frames (experiments/01_envelopes/results/trajectories.npz, mesh ground truth at 5 mm), parameter count, Mac cost per check.
Generalisation: false-safe (count, depth under the margin) and false-unsafe on held-out random reachable poses
(uniform, and near the boundary), and on library frames split by family (fit on emotions, test on dances, and the
reverse). A variant is a candidate only with no missed hit on the 13 runs and no held-out random pose under the margin passed.
Usage: python tilt_cone_v2.py [--n-train 6000] [--n-cal 20000]
Writes experiments/01_envelopes/results/tilt_cone_v2.txt and experiments/01_envelopes/results/tilt_cone_v2.json."""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse
import glob
import json
import math
import os
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

from common import BOUNDS, Clearance, RustIK, pose_from_q, q_from_pose, to_body_frame

ap = argparse.ArgumentParser()
ap.add_argument("--n-train", type=int, default=6000)
ap.add_argument("--n-cal", type=int, default=20000)
ap.add_argument("--margin", type=float, default=5.0)
a = ap.parse_args()
M = a.margin
mesh = Clearance("mesh")
D2R = math.pi / 180
LABEL = {"dying1": 1, "dance2": 1, "dance3": 1, "side_peekaboo": 1, "fear1": 1, "lonely1": 1, "curious1": 0,
         "amazed1": 0, "downcast1": 0, "welcoming2": 0, "relief1": 0, "waiting": 0, "proud3": 0}
out_lines = []


def log(s=""):
    print(s)
    out_lines.append(s)


def clear(qsi):
    return mesh(pose_from_q(qsi)) * 1e3


def tilt_dir(R):
    zt = R[:, 2]
    return math.degrees(math.acos(max(-1.0, min(1.0, zt[2])))), math.degrees(math.atan2(zt[1], zt[0])) % 360


def pose_tilt(theta, phi, x, y, z, R_yaw):
    """SI pose with tilt theta toward phi, applied on top of a yaw-only rotation (keeps the z axis direction)."""
    ax = np.array([-math.sin(phi * D2R), math.cos(phi * D2R), 0.0])
    R = Rot.from_rotvec(ax * theta * D2R).as_matrix() @ R_yaw
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def boundary_tilt(x, y, z, phi, R_yaw):
    f = lambda th: mesh(pose_tilt(th, phi, x, y, z, R_yaw)) * 1e3 >= M  # noqa: E731
    if not f(0.0):
        return 0.0
    if f(60.0):
        return 60.0
    lo, hi = 0.0, 60.0
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if f(mid) else (lo, mid)
    return lo


# ------------------------------------------------------------------ v0 table at the margin
PHI = np.arange(0, 360, 15.0)
ZS = np.array([10, 0, -10, -20, -30, -40], dtype=float)  # mm
t0 = time.time()
TM = np.array([[boundary_tilt(0, 0, z * 1e-3, p, np.eye(3)) for p in PHI] for z in ZS])
log(f"theta_max(phi, z) at {M} mm, x = y = yaw = 0 ({time.time()-t0:.0f}s); rows z [mm], cols phi [deg]")
log("z mm  " + " ".join(f"{p:4.0f}" for p in PHI))
for z, row in zip(ZS, TM):
    log(f"{z:4.0f}  " + " ".join(f"{v:4.0f}" for v in row))
# is it already squashed? ratio of the smallest to the largest limit per z level
for z, row in zip(ZS, TM):
    if row.max() > 0:
        log(f"  z {z:4.0f}: min {row.min():4.1f} deg at phi {PHI[row.argmin()]:3.0f}, max {row.max():4.1f} at phi "
            f"{PHI[row.argmax()]:3.0f}; front/back (phi 0/180) {row[0]:4.1f}/{row[12]:4.1f}, sides (90/270) {row[6]:4.1f}/{row[18]:4.1f}")


def interp_table(TMx, phi, z_mm):
    zi = min(max(np.interp(-z_mm, -ZS, np.arange(len(ZS))), 0), len(ZS) - 1)
    i0 = min(int(zi), len(ZS) - 2)
    f = zi - i0
    k = phi / 15.0
    j0 = int(k) % 24
    g = k - int(k)
    j1 = (j0 + 1) % 24
    r0 = TMx[i0, j0] * (1 - g) + TMx[i0, j1] * g
    r1 = TMx[i0 + 1, j0] * (1 - g) + TMx[i0 + 1, j1] * g
    return r0 * (1 - f) + r1 * f


# ------------------------------------------------------------------ (c) ellipse fit per z level
def ellipse_radius(p, phi):
    cx, ax_, ay = p
    c, s = math.cos(phi * D2R), math.sin(phi * D2R)
    # ray from origin t*(c, s) hits ((t c - cx)/ax)^2 + (t s / ay)^2 = 1
    A = (c / ax_) ** 2 + (s / ay) ** 2
    B = -2 * c * cx / ax_ ** 2
    C = (cx / ax_) ** 2 - 1
    disc = B * B - 4 * A * C
    if disc < 0:
        return 0.0
    return max(0.0, (-B + math.sqrt(disc)) / (2 * A))


EL = []
for row in TM:
    if row.max() <= 0:
        EL.append((0.0, 1e-3, 1e-3))
        continue
    res = least_squares(lambda p: [ellipse_radius(p, ph) - v for ph, v in zip(PHI, row)],
                        x0=[0.0, row.mean(), row.mean()], bounds=([-30, 1e-3, 1e-3], [30, 80, 80]))
    EL.append(tuple(res.x))
EL = np.array(EL)
TE = np.array([[ellipse_radius(p, ph) for ph in PHI] for p in EL])
log("\nellipse per z level (cx, ax, ay) [deg] and its rms error against the table:")
for z, p, row, rowe in zip(ZS, EL, TM, TE):
    log(f"  z {z:4.0f}: cx {p[0]:5.1f} ax {p[1]:5.1f} ay {p[2]:5.1f}  rms {np.sqrt(np.mean((row-rowe)**2)):4.1f} deg")


def base_ellipse(phi, z_mm):
    zi = min(max(np.interp(-z_mm, -ZS, np.arange(len(ZS))), 0), len(ZS) - 1)
    i0 = min(int(zi), len(ZS) - 2)
    f = zi - i0
    p = EL[i0] * (1 - f) + EL[i0 + 1] * f
    return ellipse_radius(p, phi)


# ------------------------------------------------------------------ features
def feats(kind, phi, x_mm, y_mm, yaw_deg, z_mm=0.0):
    c, s = math.cos(phi * D2R), math.sin(phi * D2R)
    f = []
    if kind in ("a", "b", "c"):
        f += [x_mm, x_mm * c, x_mm * s, y_mm, y_mm * c, y_mm * s]
    if kind in ("b", "c", "d"):
        w, aw = yaw_deg, abs(yaw_deg)
        f += [w, w * c, w * s, aw, aw * c, aw * s]
    if kind == "d":
        f = [x_mm, x_mm * c, x_mm * s, y_mm, y_mm * c, y_mm * s] + f
        f += [v * z_mm for v in f[:12]]
        f += [x_mm * x_mm, y_mm * y_mm, yaw_deg * yaw_deg, x_mm * y_mm, x_mm * yaw_deg, y_mm * yaw_deg]
    return f


def tilt_yaw_of(qsi):
    R = Rot.from_euler("xyz", qsi[3:]).as_matrix()
    th, ph = tilt_dir(R)
    return th, ph, R


# ------------------------------------------------------------------ training set: boundary tilt for random poses
rng = np.random.default_rng(21)
t0 = time.time()
TR = []
for qq in rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(a.n_train, 6)):
    th, ph, R = tilt_yaw_of(qq)
    R_yaw = Rot.from_euler("z", qq[5]).as_matrix()  # yaw part; the tilt is applied on top
    tb = boundary_tilt(qq[0], qq[1], qq[2], ph, R_yaw)
    if 0.0 < tb < 60.0:
        yaw_b = math.degrees(q_from_pose(pose_tilt(tb, ph, qq[0], qq[1], qq[2], R_yaw))[5])  # Euler yaw at the boundary pose
        TR.append((ph, qq[0] * 1e3, qq[1] * 1e3, qq[2] * 1e3, yaw_b, tb))
TR = np.array(TR)
log(f"\ntraining: {len(TR)} poses with a boundary tilt strictly inside (0, 60) deg, from {a.n_train} random poses ({time.time()-t0:.0f}s)")

MODELS = {}
for kind in ("v0", "a", "b", "c", "d"):
    base = (lambda ph, z: base_ellipse(ph, z)) if kind == "c" else (lambda ph, z: interp_table(TM, ph, z))
    if kind == "v0":
        MODELS[kind] = dict(base=base, w=np.zeros(0))
        continue
    X = np.array([feats(kind, r[0], r[1], r[2], r[4], r[3]) for r in TR])
    y = np.array([r[5] - base(r[0], r[3]) for r in TR])
    w, *_ = np.linalg.lstsq(X, y, rcond=None)
    rms0, rms1 = np.sqrt(np.mean(y ** 2)), np.sqrt(np.mean((y - X @ w) ** 2))
    MODELS[kind] = dict(base=base, w=w)
    log(f"  fit {kind}: {len(w)} coefficients, rms residual {rms0:.1f} -> {rms1:.1f} deg; w = {np.round(w, 3).tolist()}")


def theta_max(kind, phi, x_mm, y_mm, z_mm, yaw_deg, w=None):
    m = MODELS[kind]
    w = m["w"] if w is None else w
    v = m["base"](phi, z_mm)
    if len(w):
        v += float(np.dot(w, feats(kind, phi, x_mm, y_mm, yaw_deg, z_mm)))
    return v


def slack(kind, qsi, w=None):
    """theta_max - tilt [deg]; flagged when slack < delta."""
    th, ph, _ = tilt_yaw_of(qsi)
    return theta_max(kind, ph, qsi[0] * 1e3, qsi[1] * 1e3, qsi[2] * 1e3, math.degrees(qsi[5]), w) - th


# ------------------------------------------------------------------ data sets
t0 = time.time()
QC = rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(a.n_cal, 6))
DC = np.array([clear(q) for q in QC])
tr = np.load(f"{RES}/trajectories.npz")
QL, DL = tr["q"], tr["gt"][:, 2] * 1e3
RUNS = {}
for f in sorted(glob.glob(f"{ROOT}/data/played_2026-12-16/*.json")):
    n = os.path.basename(f)[:-5]
    fr = json.load(open(f))
    RUNS[n] = np.array([q_from_pose(to_body_frame(pose_from_q([d["head_pose"][k] for k in ("x", "y", "z", "roll", "pitch", "yaw")]),
                                                  d["body_yaw"])) for d in fr])
log(f"calibration set {a.n_cal} random poses, library {len(QL)} frames, {len(RUNS)} labelled runs ({time.time()-t0:.0f}s)")

NPARAM = {"v0": TM.size, "a": TM.size + 6, "b": TM.size + 12, "c": EL.size + 12, "d": TM.size + 30}
REP = {}
log(f"\nmargin {M} mm. flagged when tilt > theta_max - delta. FU = false-unsafe (library frames safe on the mesh but flagged),"
    f" miss = library frames under {M} mm on the mesh but passed.")
log(f"{'variant':10s} {'params':>6s} {'Mac us':>6s} | {'offset':14s} {'delta':>6s} | {'labels':>6s} {'missed hits':28s} | {'lib FU':>7s} {'lib miss':>8s}")
for kind in ("v0", "a", "b", "c", "d"):
    sc = np.array([slack(kind, q) for q in QC])
    sl = np.array([slack(kind, q) for q in QL])
    srun = {n: min(slack(kind, q) for q in Q) for n, Q in RUNS.items()}
    ts = []
    for q in QL[:5000]:
        t1 = time.perf_counter_ns()
        slack(kind, q)
        ts.append((time.perf_counter_ns() - t1) / 1e3)
    us = float(np.median(ts))
    unsafe_c = DC < M
    d_cal = max(0.0, float(sc[unsafe_c].max()) + 0.01)
    d_lab = max(0.0, max(srun[n] for n in LABEL if LABEL[n]) + 0.01)
    d_lib = max(0.0, float(sl[DL < M].max()) + 0.01)  # zero missed library frames (fitted on the evaluation set itself)
    rows = {}
    for name, d in (("none", 0.0), ("calibrated", d_cal), ("label-fitted", d_lab), ("library-fitted", d_lib)):
        flag_l = sl < d
        safe_l = DL >= M
        fu = float((flag_l & safe_l).sum() / safe_l.sum())
        miss = float((~flag_l & ~safe_l).sum() / max((~safe_l).sum(), 1))
        flagged = {n: srun[n] < d for n in LABEL}
        ok = sum(flagged[n] == bool(LABEL[n]) for n in LABEL)
        missed = [n for n in LABEL if LABEL[n] and not flagged[n]]
        wrong_nohit = [n for n in LABEL if not LABEL[n] and flagged[n]]
        rows[name] = dict(delta=d, labels_ok=int(ok), missed_hits=missed, flagged_nohits=wrong_nohit,
                          false_unsafe=fu, missed_lib=miss, flag_share=float(flag_l.mean()))
        log(f"{kind:10s} {NPARAM[kind]:6d} {us:6.1f} | {name:14s} {d:6.1f} | {ok:3d}/13 {','.join(missed) or '-':28s} | {fu:7.1%} {miss:8.1%}")
    REP[kind] = dict(params=NPARAM[kind], mac_us=us, offsets=rows, w=MODELS[kind]["w"].tolist())

# ------------------------------------------------------------------ generalisation on held-out data
# (1) random poses never used in the fit or in the offsets: uniform over the reachable workspace, and a dense set
#     near the boundary (mesh clearance within +-10 mm of the margin). Reachable = Rust IK within the URDF limits.
# (2) library frames split by family: refit the linear terms (boundary tilt of the frames) and the offset (zero missed
#     frame on the fit family) on emotions, test on dances, and the reverse.
ik = RustIK()


def sample_reachable(n, seed):
    g = np.random.default_rng(seed)
    out = []
    while len(out) < n:
        for q in g.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(4000, 6)):
            if ik.reachable(pose_from_q(q)):
                out.append(q)
    return np.array(out[:n])


t0 = time.time()
QU = sample_reachable(20000, 101)
DU = np.array([clear(q) for q in QU])
QB = sample_reachable(60000, 202)
DB = np.array([clear(q) for q in QB])
keep = np.abs(DB - M) <= 10.0
QB, DB = QB[keep], DB[keep]
log(f"\nheld-out sets: {len(QU)} uniform reachable poses ({(DU < M).mean():.1%} under {M} mm), {len(QB)} near-boundary poses "
    f"(mesh clearance {M-10:.0f} to {M+10:.0f} mm, {(DB < M).mean():.1%} under {M} mm) ({time.time()-t0:.0f}s)")


def fs_stats(flag, d):
    fs = ~flag & (d < M)
    safe = d >= M
    worst = float(M - d[fs].min()) if fs.any() else 0.0
    return dict(fs=int(fs.sum()), fs_share=float(fs.sum() / max((d < M).sum(), 1)), fs_overlap=int((fs & (d < 0)).sum()),
                worst_depth_below_margin=worst, worst_clearance=float(d[fs].min()) if fs.any() else None,
                fu=float((flag & safe).sum() / max(safe.sum(), 1)))


log("FS = false-safe: held-out poses under the margin on the mesh that the cone passes; depth = how far under the margin"
    " the worst one is [mm]; overlap = FS poses where the mesh shapes overlap (clearance < 0); FU = false-unsafe.")
log(f"{'variant':8s} {'offset':12s} | {'uniform: FS (overlap) worst depth   FU':42s} | {'near-boundary: FS (overlap) worst depth   FU':46s}")
HELD = {}
for kind in ("v0", "a", "b", "c", "d"):
    su = np.array([slack(kind, q) for q in QU])
    sb = np.array([slack(kind, q) for q in QB])
    for off in ("label-fitted", "calibrated"):
        dlt = REP[kind]["offsets"][off]["delta"]
        u, b = fs_stats(su < dlt, DU), fs_stats(sb < dlt, DB)
        HELD[f"{kind}|{off}"] = dict(uniform=u, band=b)
        log(f"{kind:8s} {off:12s} | {u['fs']:6d} ({u['fs_overlap']:5d}) {u['worst_depth_below_margin']:8.1f} mm {u['fu']:7.1%}      | "
            f"{b['fs']:6d} ({b['fs_overlap']:5d}) {b['worst_depth_below_margin']:8.1f} mm {b['fu']:7.1%}")

# (2) library split by family
names = [str(x) for x in tr["names"]]
fam = np.array(["emo" if names[i].startswith("emo:") else "dance" for i in tr["nid"]])
t0 = time.time()
sub = np.arange(0, len(QL), 4)
LB = []  # (index, phi, x, y, z, yaw_b, theta*)
for i in sub:
    q = QL[i]
    th, ph, _ = tilt_yaw_of(q)
    R_yaw = Rot.from_euler("z", q[5]).as_matrix()
    tb = boundary_tilt(q[0], q[1], q[2], ph, R_yaw)
    if 0.0 < tb < 60.0:
        yb = math.degrees(q_from_pose(pose_tilt(tb, ph, q[0], q[1], q[2], R_yaw))[5])
        LB.append((i, ph, q[0] * 1e3, q[1] * 1e3, q[2] * 1e3, yb, tb))
LB = np.array(LB)
log(f"\nlibrary split by family: boundary tilt of {len(LB)} frames (every 4th frame, boundary inside (0, 60) deg) ({time.time()-t0:.0f}s)")
log(f"{'variant':8s} {'fit -> test':16s} {'delta':>6s} | {'test FS (overlap) worst depth':32s} {'test FU':>8s}")
SPLIT = {}
for kind in ("a", "b", "c", "d"):
    base = MODELS[kind]["base"]
    for fit_f, test_f in (("emo", "dance"), ("dance", "emo")):
        rows_fit = LB[fam[LB[:, 0].astype(int)] == fit_f]
        X = np.array([feats(kind, r[1], r[2], r[3], r[5], r[4]) for r in rows_fit])
        y = np.array([r[6] - base(r[1], r[4]) for r in rows_fit])
        w, *_ = np.linalg.lstsq(X, y, rcond=None)
        mf, mt = fam == fit_f, fam == test_f
        s_fit = np.array([slack(kind, q, w) for q in QL[mf]])
        dlt = max(0.0, float(s_fit[DL[mf] < M].max()) + 0.01) if (DL[mf] < M).any() else 0.0
        s_test = np.array([slack(kind, q, w) for q in QL[mt]])
        st = fs_stats(s_test < dlt, DL[mt])
        SPLIT[f"{kind}|{fit_f}->{test_f}"] = dict(delta=dlt, **st)
        log(f"{kind:8s} {fit_f + ' -> ' + test_f:16s} {dlt:6.1f} | {st['fs']:6d} ({st['fs_overlap']:5d}) {st['worst_depth_below_margin']:8.1f} mm      {st['fu']:8.1%}")

cand = []
for kind in ("v0", "a", "b", "c", "d"):
    for off in ("label-fitted", "calibrated"):
        r = REP[kind]["offsets"][off]
        h = HELD[f"{kind}|{off}"]
        ok = not r["missed_hits"] and h["uniform"]["fs"] == 0 and h["band"]["fs"] == 0
        if ok:
            cand.append(f"{kind}|{off}")
log("\ncandidate rule: no missed hit on the 13 runs AND no held-out random pose under the margin passed (uniform and near-boundary).")
log(f"candidates: {', '.join(cand) if cand else 'none'}")

mesh_unsafe = float((DL < M).mean())
log(f"\nreference: the mesh model flags {mesh_unsafe:.1%} of library frames; GJK full hull false-unsafe 0.04 % (build_strategies)")
json.dump(dict(margin=M, phi=PHI.tolist(), z=ZS.tolist(), tm=np.round(TM, 2).tolist(), ellipse=np.round(EL, 3).tolist(),
               variants=REP, heldout=HELD, split=SPLIT, candidates=cand, n_heldout=dict(uniform=int(len(QU)), band=int(len(QB))),
               n_train=int(len(TR))), open(f"{RES}/tilt_cone_v2.json", "w"), indent=1)
open(f"{RES}/tilt_cone_v2.txt", "w").write("\n".join(out_lines) + "\n")
