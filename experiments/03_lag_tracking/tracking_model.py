"""Coupled tracking model of the head (#42): the six Stewart motors drive one rigid head, so their lags are coupled.

The per-motor lag model (experiments/03_lag_tracking/overshoot_model.py) gives every motor its own dead time and second-order lag. On
the filtered side_to_side_sway it predicts the rods 2.5-3 mm too far from the lip, whatever runs it is fitted
on, and no per-motor nonlinearity tried (acceleration, velocity or error saturation, Coulomb friction, dead band)
closes the gap held out by move (docs/filter_v2.md, "Tracking model"). The motors are position servos that push
one rigid head through the rods: the head's mass and inertia couple them, and the head moves in modes of the
whole platform. A lateral sway is the slowest, least damped mode (about 10-12 rad/s), so a short z/x correction
at the end of a sway does not stop the head's lateral momentum, which is what the filtered runs show.

Model (linearised about the neutral pose, J = dq/dx the Stewart Jacobian there, x = (x, y, z, roll, pitch, yaw)):

    Mq q'' = kp (q_target(t - d) - q) - kd q' - b Mq q'      Mq = J^-T M J^-1 + Ir I

with M the head's generalised mass (mass m, inertias Ixx Iyy Izz about the head centre, centre of mass h above
it), Ir the reflected rotor inertia of each motor, kp = 1 (the masses are relative to the servo stiffness), a
servo damping kd, a joint damping b and one dead time d for the six motors: 9 parameters. It is linear and
time-invariant, so the filter uses its 6 x 6 step-response matrix (``reachy_collision.filter_v2.Tracking``).
The static pose-dependent offset (load, compliance) is then fitted as for the per-motor model: q += K q + b0.
Body yaw keeps its per-motor lag. Targets beyond the joint limits are saturated first, as the motors do.

Validation (by move: 5 folds of whole moves, every run of a held-out move left out of the fit), on every 1x
simple-page run of logs/ui (original, v1, v2 and optimised): the head clearance (rim60 + head hull) and the
rim-lip centre-line distance of each rod, measured against predicted, every 20 ms of playback.

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/03_lag_tracking/tracking_model.py            # fit + validate -> experiments/03_lag_tracking/results/tracking_model*.{json,txt}
    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/03_lag_tracking/tracking_model.py --no-cv    # fit only
"""

from __future__ import annotations

import argparse
import collections
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.linalg import expm
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import overshoot_model as om  # noqa: E402

OUT = ROOT / "experiments/03_lag_tracking/results/tracking_model.json"
GRID = om.GRID  # 10 ms
SUB = 5
NAMES = ("log_m", "log_ixx", "log_iyy", "log_izz", "h_m", "log_kd", "d_s", "log_b", "log_ir")
P0 = np.array([0.0, -5.7, -4.9, -6.4, 0.0, -2.9, 0.03, 1.4, np.log(1e-4)])
LOWER = [-10, -20, -20, -20, -0.1, -10, 0.0, -10, -20]
UPPER = [10, 0, 0, 0, 0.1, 5, 0.1, 5, 5]
FOLDS = 5
CONTACT_FREE_MM = 1.0  # a run whose logged clearance (pollen-coarse) goes below this touched the shell
# Runs labelled as touching (data/labels_operator_2026-12-17.jsonl), per command kind: their measured minimum is
# the contact level, so the prediction may only read lower there. Retract poses rest on the shell by design.
TOUCHED = {
    "off": ("dance2", "dance3", "lonely1", "fear1", "side_peekaboo", "headbanger_combo", "irritated2", "dying1",
            "scared1", "helpful1", "side_to_side_sway"),
    "on": ("dance2", "dance3", "lonely1", "fear1", "headbanger_combo", "irritated2", "dying1", "helpful1",
           "side_to_side_sway"),
    "v2": ("helpful1", "dance2", "side_to_side_sway", "dance3"),
    "opt": ("dying1",),
}
RETRACT = ("waiting", "mini-deep-sleep")


# ---------------------------------------------------------------------------------------------- the model
def clamp(q):
    """Joint targets as the motors take them: saturated at the joint limits (some original moves ask for more;
    curious1 asks stewart_4 for -95 deg and the motor stops at -80)."""
    from reachy_collision.kinematics import JOINT_LIMITS

    return np.clip(q, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])


def jacobian0():
    """dq/dx of the six Stewart joints at the neutral pose (x y z [m], roll pitch yaw [rad])."""
    return om.StewartKinematics().jac(np.zeros(6))


def _skew(c):
    return np.array([[0, -c[2], c[1]], [c[2], 0, -c[0]], [-c[1], c[0], 0]])


def matrices(p, J0):
    """(A, B, d): q'' = A (u(t - d) - q) - B q' for the parameters ``p`` (NAMES)."""
    lm, lix, liy, liz, h, lkd, d, lb, lir = p
    m, S = np.exp(lm), _skew([0.0, 0.0, h])
    M = np.block([[m * np.eye(3), -m * S], [m * S, np.diag(np.exp([lix, liy, liz])) - m * S @ S]])
    Ji = np.linalg.inv(J0)
    A = np.linalg.inv(Ji.T @ M @ Ji + np.exp(lir) * np.eye(6))
    return A, np.exp(lkd) * A + np.exp(lb) * np.eye(6), np.full(6, float(d))


def _discrete(A, B, h):
    Ac = np.zeros((12, 12))
    Ac[:6, 6:] = np.eye(6)
    Ac[6:, :6], Ac[6:, 6:] = -A, -B
    Bc = np.zeros((12, 6))
    Bc[6:] = A
    E = expm(np.block([[Ac, Bc], [np.zeros((6, 18))]]) * h)
    return E[:12, :12], E[:12, 12:]


def simulate(U, y0, A, B, d, dt=GRID, sub=SUB):
    """U (n, m, 6) joint targets of m runs on a dt grid, held; y0 (m, 6) rest. Returns (n, m, 6).

    Dead time by linear interpolation of the input, then the exact discretisation of the linear system on ``sub``
    substeps per sample (input held over each substep)."""
    n = U.shape[0]
    h = dt / sub
    Phi, Gam = _discrete(A, B, h)
    t = np.arange(n * sub) * h
    Ud = np.empty((n * sub,) + U.shape[1:])
    for j in range(6):
        src = np.clip((t - d[j]) / dt, 0, n - 1)
        i0 = np.floor(src).astype(int)
        i1 = np.minimum(i0 + 1, n - 1)
        f = (src - i0)[:, None]
        Ud[:, :, j] = (1 - f) * U[i0, :, j] + f * U[i1, :, j]
    x = np.concatenate([y0, np.zeros_like(y0)], axis=1).T  # (12, m)
    out = np.empty(U.shape)
    for s in range(n * sub):
        if s % sub == 0:
            out[s // sub] = x[:6].T
        x = Phi @ x + Gam @ Ud[s].T
    return out


def step_response(A, B, d, tau):
    """G (6, 6, len(tau)): joint i at time tau after a unit step of target j at 0 (held)."""
    Ac = np.zeros((12, 12))
    Ac[:6, 6:] = np.eye(6)
    Ac[6:, :6], Ac[6:, 6:] = -A, -B
    Bc = np.zeros((12, 6))
    Bc[6:] = A
    G = np.zeros((6, 6, len(tau)))
    for k, t in enumerate(np.asarray(tau, float) - d[0]):
        if t > 0:
            G[:, :, k] = expm(np.block([[Ac, Bc], [np.zeros((6, 18))]]) * t)[:6, 12:]
    return G


class CoupledModel:
    """Coupled Stewart lag + static offset, body yaw on its per-motor lag (``joints['body_yaw']``)."""

    def __init__(self, doc):
        c = doc["coupled"]
        self.A, self.B, self.d = (np.asarray(c[k], float) for k in ("A", "B", "d"))
        self.K = np.asarray(c["static"]["K"], float)
        self.b = np.asarray(c["static"]["b"], float)
        self.yaw = doc["joints"]["body_yaw"]

    @classmethod
    def load(cls, path=OUT):
        return cls(json.loads(Path(path).read_text()))

    def lag(self, q, dt=GRID, y0=None):
        q = clamp(q)
        y0 = q[0] if y0 is None else y0
        out = np.empty_like(q)
        out[:, 0] = om.simulate(q[:, 0], dt, **self.yaw, y0=y0[0])
        out[:, 1:] = simulate(q[:, None, 1:], np.asarray(y0[1:], float)[None], self.A, self.B, self.d, dt)[:, 0]
        return out

    def predict(self, q, dt=GRID, y0=None):
        out = self.lag(q, dt, y0)
        out[:, 1:] += out[:, 1:] @ self.K.T + self.b
        return out


# ---------------------------------------------------------------------------------------------- data
def all_runs():
    """Every 1x simple-page run with a playback (original, v1, v2, optimised)."""
    out = []
    for p in sorted(glob.glob(str(ROOT / "logs/ui/*.jsonl"))):
        rows = [json.loads(line) for line in open(p)]
        h = rows[0]
        if (h.get("event") != "settings" or h.get("page") != "simple" or h.get("speed") != 1.0
                or sum(r["event"] == "state" for r in rows) <= 100 or sum(r["event"] == "tick" for r in rows) <= 10):
            continue
        kind = "v2" if h.get("v2") else "opt" if h.get("optimized") else "on" if h.get("filter_on") else "off"
        out.append((p, h["move"], kind))
    return out


def _load(args):
    p, move, kind = args
    r = om.load_run(p)
    win = om.playback_window(r)
    idx = np.clip(np.searchsorted(r["state_t"], r["t"], side="right") - 1, 0, len(r["states"]) - 1)
    seeds = np.array([np.r_[np.array(r["states"][i]["measured"]["target_head_pose"]["m"], float),
                            r["states"][i]["measured"]["target_body_yaw"]] for i in idx])
    return dict(path=os.path.basename(p), move=move, kind=kind, t=r["t"], target=r["target"],
                measured=r["measured"], clearance=r["clearance"], win=win, seeds=seeds)


def load_runs(ex):
    return list(ex.map(_load, all_runs(), chunksize=4))


def pack(runs):
    n = max(len(r["t"]) for r in runs)
    U, Y, y0 = np.zeros((n, len(runs), 6)), np.full((n, len(runs), 6), np.nan), np.zeros((len(runs), 6))
    for i, r in enumerate(runs):
        k = len(r["t"])
        q = clamp(r["target"])[:, 1:]
        U[:k, i], U[k:, i] = q, q[-1]
        y = r["measured"][:, 1:].copy()
        y[r["clearance"] < om.CONTACT_MM] = np.nan  # pressed against the shell: not following its targets
        Y[:k, i] = y
        y0[i] = r["measured"][0, 1:]
    return U, Y, y0


# ---------------------------------------------------------------------------------------------- fitting
def fit_coupled(runs, J0, iters=60, every=6):
    U, Y, y0 = pack(runs)
    mask = np.isfinite(Y)

    def res(p):
        A, B, d = matrices(p, J0)
        return (simulate(U, y0, A, B, d) - Y)[mask][::every]

    f = least_squares(res, P0, bounds=(LOWER, UPPER), diff_step=1e-3, max_nfev=iters)
    A, B, d = matrices(f.x, J0)
    L = simulate(U, y0, A, B, d)
    X, T = [], []
    for i, r in enumerate(runs):
        k = len(r["t"])
        free = r["clearance"] >= om.CONTACT_MM
        X.append(np.column_stack([L[:k, i], np.ones(k)])[free])
        T.append((r["measured"][:, 1:] - L[:k, i])[free])
    X, T = np.vstack(X), np.vstack(T)
    W = np.linalg.solve(X.T @ X + 1e-3 * np.eye(7), X.T @ T)
    return {"params": dict(zip(NAMES, map(float, f.x))), "A": A.tolist(), "B": B.tolist(), "d": d.tolist(),
            "J0": J0.tolist(), "static": {"K": W[:6].T.tolist(), "b": W[6].tolist()},
            "train_rms_deg": float(np.degrees(np.sqrt(np.mean(f.fun ** 2))))}


def _fit_joint(args):
    runs, k = args
    return k, om.fit_joint(runs, k)


def fit_per_joint(runs, ex):
    params = {om.JOINTS[k]: p for k, p in ex.map(_fit_joint, [(runs, k) for k in range(7)])}
    K, b = om.fit_static(runs, params)
    return params, K, b


def _fit_coupled_job(args):
    runs, J0 = args
    return fit_coupled(runs, J0)


def folds(runs):
    """Move -> fold: moves sorted by their number of runs, dealt round robin (the riskiest moves land apart)."""
    cnt = collections.Counter(r["move"] for r in runs)
    order = sorted(cnt, key=lambda m: (-cnt[m], m))
    return {m: i % FOLDS for i, m in enumerate(order)}


# ---------------------------------------------------------------------------------------------- geometry
_G = {}


def _geometry(args):
    """Head clearance (rim60 + head hull) and per-rod rim-lip distance of a joint series, every 20 ms of playback."""
    seeds, Q, sel = args
    if not _G:
        from reachy_collision.filter_v2 import HeadShell
        from reachy_collision.kinematics import Kinematics
        from reachy_collision.rod_lip import RodLip

        _G.update(kin=Kinematics(automatic_body_yaw=False), head=HeadShell("rim60"), lip=RodLip())
    from reachy_collision.frames import world_to_body

    kin, head, lip = _G["kin"], _G["head"], _G["lip"]
    H, C, prev = np.full(len(sel), np.nan), np.full((len(sel), 6), np.nan), None
    for n, i in enumerate(sel):
        s = seeds[i]
        seed = prev if prev is not None else world_to_body(s[:16].reshape(4, 4), s[16])
        F = kin.fk(np.r_[0.0, Q[i, 1:]], seed)
        if not np.all(np.isfinite(F)):
            F = kin.fk(np.r_[0.0, Q[i, 1:]], world_to_body(s[:16].reshape(4, 4), s[16]))
            if not np.all(np.isfinite(F)):
                prev = None
                continue
        prev = F
        H[n] = head.contact(F)[0]
        r = lip.per_rod(F, Q[i, 1:])
        if r is not None:
            C[n] = r[0]
    return H, C


def geometry(runs, preds, ex):
    return dict(zip([r["path"] for r in runs], ex.map(
        _geometry, [(r["seeds"], preds[r["path"]], np.where(r["win"])[0][::2]) for r in runs], chunksize=4)))


def scores(runs, meas, pred):
    """Per group (original / filtered / v2), predicted - measured: p5 and median of the head clearance and of the
    closest rod's lip distance over a run (mean and mean |.| over the runs), and per tick near the shell (head
    < 15 mm, rod < 10 mm: p5 / p50 / p95 and RMS). Runs that touched (labelled, or logged clearance < 1 mm) and
    the retract poses are scored apart ("touched f": the filtered runs that still touched; there the prediction
    should not read higher than measured, their measured value being the contact level)."""
    out = {}
    for grp, kinds, touched in (("original", ("off",), False), ("filtered", ("on", "v2", "opt"), False),
                                ("v2", ("v2",), False), ("touched f", ("on", "v2", "opt"), True)):
        acc = collections.defaultdict(list)
        for r in runs:
            hit = (r["move"] in TOUCHED[r["kind"]] or float(r["clearance"][r["win"]].min()) < CONTACT_FREE_MM)
            if r["kind"] not in kinds or r["move"] in RETRACT or hit != touched:
                continue
            Hm, Cm = meas[r["path"]]
            Hp, Cp = pred[r["path"]]
            ok = np.isfinite(Hm) & np.isfinite(Hp) & (Hm >= 0)
            acc["head_tick"] += list((Hp - Hm)[ok & (Hm < 15)])
            if ok.sum() > 5:
                acc["head_p5"].append(np.percentile(Hp[ok], 5) - np.percentile(Hm[ok], 5))
                acc["head_p50"].append(np.median(Hp[ok]) - np.median(Hm[ok]))
            cm, cp = np.nanmin(Cm, axis=1), np.nanmin(Cp, axis=1)
            okr = np.isfinite(cm) & np.isfinite(cp)
            acc["rod_tick"] += list((Cp - Cm)[np.isfinite(Cm) & np.isfinite(Cp) & (Cm < 10)])
            if okr.sum() > 5:
                acc["rod_p5"].append(np.percentile(cp[okr], 5) - np.percentile(cm[okr], 5))
                acc["rod_p50"].append(np.median(cp[okr]) - np.median(cm[okr]))
        row = {"runs": len(acc["head_p5"])}
        for k in ("head_p5", "head_p50", "rod_p5", "rod_p50"):
            a = np.array(acc[k])
            row[k] = {"mean": float(a.mean()), "mean_abs": float(np.abs(a).mean())} if len(a) else None
        for k in ("head_tick", "rod_tick"):
            a = np.array(acc[k])
            row[k] = {"p5": float(np.percentile(a, 5)), "p50": float(np.median(a)), "p95": float(np.percentile(a, 95)),
                      "rms": float(np.sqrt(np.mean(a ** 2))), "n": len(a)} if len(a) else None
        out[grp] = row
    return out


def per_move(runs, meas, pred):
    """move, original/filtered -> mean over the runs of (predicted - measured) minimum head clearance and minimum
    rod distance (raw runs that touched read lower predicted: their measured minimum is the contact level)."""
    acc = collections.defaultdict(lambda: collections.defaultdict(list))
    for r in runs:
        Hm, Cm = meas[r["path"]]
        Hp, Cp = pred[r["path"]]
        key = f"{r['move']} {'original' if r['kind'] == 'off' else 'filtered'}"
        acc[key]["head"].append(float(np.nanmin(Hp) - np.nanmin(Hm)))
        acc[key]["rod"].append(float(np.nanmin(Cp) - np.nanmin(Cm)))
    return {k: {"runs": len(v["head"]), "head": float(np.mean(v["head"])), "rod": float(np.mean(v["rod"]))}
            for k, v in sorted(acc.items())}


def fmt(name, s):
    lines = []
    for g, d in s.items():
        if d["head_p5"] is None:
            continue
        ht, rt = d["head_tick"], d["rod_tick"]
        lines.append(
            f"  {name:24s} {g:8s} {d['runs']:3d} runs | head p5 {d['head_p5']['mean']:+5.2f} (|{d['head_p5']['mean_abs']:4.2f}|) "
            f"p50 {d['head_p50']['mean']:+5.2f} (|{d['head_p50']['mean_abs']:4.2f}|), near ticks p5/p50/p95 {ht['p5']:+5.1f} "
            f"{ht['p50']:+5.1f} {ht['p95']:+5.1f} RMS {ht['rms']:4.2f} | rod p5 {d['rod_p5']['mean']:+5.2f} "
            f"(|{d['rod_p5']['mean_abs']:4.2f}|) p50 {d['rod_p50']['mean']:+5.2f} (|{d['rod_p50']['mean_abs']:4.2f}|), near "
            f"ticks {rt['p5']:+5.1f} {rt['p50']:+5.1f} {rt['p95']:+5.1f} RMS {rt['rms']:4.2f}")
    return lines


# ---------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-cv", action="store_true", help="fit on every run only, no validation")
    args = ap.parse_args()
    J0 = jacobian0()
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        runs = load_runs(ex)
        print(f"{len(runs)} runs, {len({r['move'] for r in runs})} moves")
        fold = folds(runs)
        light = [dict({k: r[k] for k in ("path", "t", "measured", "clearance")}, target=clamp(r["target"])) for r in runs]
        jobs = [[lr for lr, r in zip(light, runs) if fold[r["move"]] != f] for f in range(FOLDS)] if not args.no_cv else []
        coupled = list(ex.map(_fit_coupled_job, [(tr, J0) for tr in [light] + jobs]))
        per_joint = [fit_per_joint(tr, ex) for tr in [light] + jobs]
        full = coupled[0]
        doc = {"model": "coupled: one rigid head on six position servos, linearised at the neutral pose "
                        "(experiments/03_lag_tracking/tracking_model.py); 'joints'/'static': the per-motor model refitted on the same runs, "
                        "for the native port and the trajectory optimiser until they take the coupled form (#42)",
               "coupled": full, "joints": per_joint[0][0],
               "static": {"K": per_joint[0][1].tolist(), "b": per_joint[0][2].tolist()},
               "training_runs": len(runs), "moves": sorted({r["move"] for r in runs})}
        OUT.write_text(json.dumps(doc, indent=1) + "\n")
        A = np.asarray(full["A"])
        print(f"wrote {OUT.relative_to(ROOT)}: modes {np.round(np.sqrt(np.sort(np.linalg.eigvals(A).real)), 1)} rad/s, "
              f"dead time {full['params']['d_s'] * 1e3:.0f} ms, train RMS {full['train_rms_deg']:.2f} deg")
        if args.no_cv:
            return
        old = {"head channel (#30)": om.TrackingModel.load(ROOT / "experiments/03_lag_tracking/results/overshoot_model.json"),
               "rod channel (#30)": om.TrackingModel.load(ROOT / "experiments/06_rods/results/overshoot_model_rods.json")}
        cv_pj = {f: om.TrackingModel(*per_joint[f + 1]) for f in range(FOLDS)}
        cv_cp = {f: CoupledModel({"coupled": coupled[f + 1], "joints": per_joint[f + 1][0]}) for f in range(FOLDS)}
        meas = geometry(runs, {r["path"]: r["measured"] for r in runs}, ex)
        variants = {k: {r["path"]: m.predict(clamp(r["target"]), GRID, r["measured"][0]) for r in runs}
                    for k, m in old.items()}
        variants["per motor, held out"] = {r["path"]: cv_pj[fold[r["move"]]].predict(clamp(r["target"]), GRID,
                                                                                      r["measured"][0]) for r in runs}
        variants["coupled, held out"] = {r["path"]: cv_cp[fold[r["move"]]].predict(r["target"], GRID, r["measured"][0])
                                         for r in runs}
        cp_all = CoupledModel(doc)
        variants["coupled, all runs"] = {r["path"]: cp_all.predict(r["target"], GRID, r["measured"][0]) for r in runs}
        geo = {k: geometry(runs, v, ex) for k, v in variants.items()}
    res = {k: scores(runs, meas, g) for k, g in geo.items()}
    moves = {k: per_move(runs, meas, g) for k, g in geo.items()}
    lines = [f"Tracking model validation (#42): {len(runs)} runs at 1x, {len(fold)} moves, held out by move "
             f"({FOLDS} folds: " + "; ".join(", ".join(m for m in fold if fold[m] == f) for f in range(FOLDS)) + ")",
             "predicted - measured [mm] (> 0: the model is optimistic): p5 and median of the head clearance and of the "
             "closest rod's lip distance per run (mean, mean |.|); per tick near the shell (head < 15 mm, rod < 10 mm). "
             "original / filtered / v2: runs with no labelled contact; touched f: filtered runs that still touched "
             "(their measured value is the contact level: the prediction should not read higher). The #30 models were "
             "fitted on most of these runs (not held out)."]
    for k, s in res.items():
        lines += fmt(k, s)
    lines.append("per move, mean over runs of the minimum, predicted - measured, head / rod [mm] (all runs; originals "
                 "that touched read low)")
    keys = list(moves)
    for mv in moves[keys[0]]:
        lines.append(f"  {mv:34s} " + "  ".join(f"{moves[k][mv]['head']:+6.1f}/{moves[k][mv]['rod']:+5.1f}" for k in keys))
    lines.append("  columns: " + ", ".join(keys))
    (ROOT / "experiments/03_lag_tracking/results/tracking_model_cv.txt").write_text("\n".join(lines) + "\n")
    (ROOT / "experiments/03_lag_tracking/results/tracking_model_cv.json").write_text(json.dumps({"scores": res, "per_move": moves}, indent=1) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
