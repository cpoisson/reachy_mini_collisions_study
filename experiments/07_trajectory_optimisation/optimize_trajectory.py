"""Offline whole-trajectory optimisation of a library move against the shell, on the PREDICTED measured pose.

The per-tick filter reacts late (it projects only when a target becomes unsafe) and catches up slowly, and
the real head still overshoots its targets. Here the whole move is known in advance, so a smooth correction
is optimised over all of it at once:

* variables: a cubic B-spline correction (knots every ``--knot-s``) per head axis in the body frame
  (x, y, z, roll, pitch, yaw), added to the original; body yaw, antennas and timing are not changed;
* cost: weighted squared deviation (mm, deg) + its velocity (expressiveness: same velocity profile),
  head yaw weighted ``--yaw-weight`` times more (keep the look direction), plus a stiff penalty on any axis
  going further from neutral than the original (reduce, never exaggerate);
* constraint (quadratic penalty, increased until met): clearance >= margin (default rim60, 3 mm) on the
  targets AND on the predicted measured poses: daemon IK -> per-motor tracking model
  (experiments/03_lag_tracking/overshoot_model.py: dead time + second-order lag, body yaw included) -> forward kinematics.
  The penalty gradient follows the clearance gradient, so only the axes that bring the head to the shell
  move, by as much as needed.

Checks after the fit: joint limits and IK on every target, library speed caps at 1x and the player's
1.25x bound on the original's speeds. Compares original / per-tick filter (pollen-coarse 8 mm, as the live
UI) / optimised, writes experiments/07_trajectory_optimisation/results/optimisation_<move>.json and .npz (plotted by experiments/07_trajectory_optimisation/plot_optimisation.py)
and exports demo/s0/<move>.optimized.json (schema reachy-collision-trajectory/1, kind "filtered").

    HF_HUB_OFFLINE=1 python experiments/07_trajectory_optimisation/optimize_trajectory.py dying1
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/03_lag_tracking"))

from reachy_collision import Envelope  # noqa: E402
from reachy_collision.frames import body_to_world, pose_from_xyzrpy, world_to_body, xyzrpy_from_pose  # noqa: E402
from reachy_collision.kinematics import JOINT_LIMITS, Kinematics  # noqa: E402
from reachy_collision.moves import KNOWN_HITS  # noqa: E402
from overshoot_model import StewartKinematics, TrackingModel  # noqa: E402

DT = 0.02
SCALE = np.array([1e3, 1e3, 1e3, 180 / math.pi, 180 / math.pi, 180 / math.pi])  # -> mm, deg
AXES = ("x", "y", "z", "roll", "pitch", "yaw")
LIMIT_BUFFER = math.radians(2)


def axes_of(head_world, body_yaw):
    return xyzrpy_from_pose(world_to_body(head_world, body_yaw))


def pose_of(a):
    return pose_from_xyzrpy(*a)


class Predictor:
    """Commanded body-frame axes -> Stewart joints (daemon IK) -> predicted measured joints -> predicted axes.

    The body yaw does not enter: the shell turns with the body, so the head-to-shell pose depends on the six
    Stewart motors only (the body-yaw lag turns the head in the world, not relative to the shell)."""

    def __init__(self, model: TrackingModel, n, geometry):
        self.sk = StewartKinematics()
        self.H = model.matrices(n, DT)[1:]
        self.M = np.eye(6) + model.K
        self.b = model.b
        self.env = Envelope(geometry)

    def run(self, A):
        """(Q, Js, Qp, predicted axes, Jacobians at the predicted axes) for commanded axes A (n, 6)."""
        Q = np.array([self.sk.ik(a) for a in A])
        Js = [self.sk.jac(a, q) for a, q in zip(A, Q)]
        lag = np.column_stack([Q[0, j] + self.H[j] @ (Q[:, j] - Q[0, j]) for j in range(6)])
        Qp = lag @ self.M.T + self.b
        fk = [self.sk.fk(qp, a) for qp, a in zip(Qp, A)]
        return Q, Js, Qp, np.array([f[0] for f in fk]), [f[1] for f in fk]

    def clearance(self, a):
        return self.env.clearance_body(pose_of(a), witness=False)

    def grad(self, a, c, eps=(1e-5,) * 3 + (1e-4,) * 3):
        g = np.empty(6)
        for i in range(6):
            b = a.copy()
            b[i] += eps[i]
            g[i] = (self.clearance(b) - c) / eps[i]
        return g


def basis(n, knot_s):
    t = np.arange(n) * DT
    inner = np.linspace(t[0], t[-1], max(2, int(round(t[-1] / knot_s)) + 1))
    knots = np.r_[[inner[0]] * 3, inner, [inner[-1]] * 3]
    return BSpline.design_matrix(t, knots, 3).toarray()


def reachable(pred, a):
    q = pred.sk.ik(a)
    lo, hi = JOINT_LIMITS[1:, 0] + LIMIT_BUFFER, JOINT_LIMITS[1:, 1] - LIMIT_BUFFER
    return bool(np.all(np.isfinite(q)) and np.all(q >= lo) and np.all(q <= hi))


def reachable_start(A0, pred, B, rounds=20):
    """Initial spline coefficients (scaled units) that bring every target within IK reach and the joint
    limits: unreachable frames are shrunk toward neutral in 5 % steps, the spline is fitted to that, and
    frames still out of reach after the fit are shrunk further."""
    shrink = np.ones(len(A0))
    bad = np.array([not reachable(pred, a) for a in A0])
    P = np.zeros((B.shape[1], 6))
    for _ in range(rounds):
        if not bad.any():
            return P
        shrink[bad] = np.maximum(shrink[bad] - 0.05, 0.0)
        for k in np.where(bad)[0]:
            while shrink[k] > 0 and not reachable(pred, shrink[k] * A0[k]):
                shrink[k] = max(shrink[k] - 0.05, 0.0)
        P = np.linalg.lstsq(B, ((shrink - 1)[:, None] * A0) * SCALE, rcond=None)[0]
        A = A0 + B @ P / SCALE
        bad = np.array([not reachable(pred, a) for a in A])
    raise RuntimeError(f"{int(bad.sum())} frames stay out of reach after shrinking toward neutral")


def optimise(A0, pred: Predictor, margin, *, knot_s=0.1, vel_weight=0.02, yaw_weight=10.0, grow_weight=10.0,
             buffer=0.3, log=print):
    n = len(A0)
    B = basis(n, knot_s)
    m = B.shape[1]
    w = np.array([1, 1, 1, 1, 1, yaw_weight], float)
    D = (np.eye(n, k=1) - np.eye(n))[:-1] / DT
    goal = margin + buffer
    S0 = A0 * SCALE
    stats = {"evals": 0}

    def unpack(p):
        return B @ p.reshape(m, 6) / SCALE  # correction in SI units

    def f(p, rho):
        stats["evals"] += 1
        P = p.reshape(m, 6)
        dS = B @ P  # mm / deg
        cost = float(np.sum(w * dS ** 2) + vel_weight * np.sum(w * (D @ dS) ** 2)) / n
        g_dev = B.T @ (2 * w * dS + vel_weight * 2 * D.T @ (w * (D @ dS))) / n
        # reduce, never exaggerate: no axis may go further from neutral than the original
        S = S0 + dS
        ex = np.maximum(np.abs(S) - np.abs(S0), 0)
        cost += grow_weight * float(np.sum(ex ** 2)) / n
        g_dev += B.T @ (2 * grow_weight * ex * np.sign(S)) / n
        A = A0 + dS / SCALE
        Q, Js, Qp, Ap, Jp = pred.run(A)
        if not (np.all(np.isfinite(Q)) and np.all(np.isfinite(Ap))):
            return 1e12, np.zeros_like(p)
        gA = np.zeros((n, 6))
        gQp = np.zeros((n, 6))
        pen = 0.0
        # joint limits (targets and prediction), 2 degrees inside
        lo, hi = JOINT_LIMITS[1:, 0] + LIMIT_BUFFER, JOINT_LIMITS[1:, 1] - LIMIT_BUFFER
        for X, G in ((Q, "target"), (Qp, "pred")):
            over = np.maximum(X - hi, 0) - np.maximum(lo - X, 0)
            if np.any(over):
                pen += rho * 1e4 * float(np.sum(over ** 2))
                gq = 2 * rho * 1e4 * over
                if G == "target":
                    gA += np.einsum("kji,kj->ki", np.array(Js), gq)
                else:
                    gQp += gq
        for k in range(n):
            for which, a in (("target", A[k]), ("pred", Ap[k])):
                c = pred.clearance(a)
                if c < goal:
                    v = goal - c
                    pen += rho * v * v
                    gc = -2 * rho * v * pred.grad(a, c)
                    if which == "target":
                        gA[k] += gc
                    else:  # d axes_pred / d q_pred = Jp^-1
                        gQp[k] += np.linalg.solve(Jp[k].T, gc)
        gL = gQp @ pred.M  # through the static map q_pred = M lag + b
        gQ = np.column_stack([pred.H[j].T @ gL[:, j] for j in range(6)])
        # predicted = q[0] + H (q - q[0]) and H[:, 0] = 0: frame 0 also sets the rest point
        gQ[0] = [gL[:, j] @ (1 - pred.H[j].sum(1)) for j in range(6)]
        for k in range(n):
            gA[k] += Js[k].T @ gQ[k]
        g_pen = B.T @ (gA / SCALE)
        return cost + pen / n, (g_dev + g_pen / n).ravel()

    t0 = time.perf_counter()
    p = reachable_start(A0, pred, B).ravel()
    for rho in (1.0, 10.0, 100.0, 1e3, 1e4, 1e5):
        r = minimize(f, p, args=(rho,), jac=True, method="L-BFGS-B", options={"maxiter": 300, "gtol": 1e-8})
        p = r.x
        A = A0 + unpack(p)
        Ap = pred.run(A)[3]
        c_t = min(pred.clearance(a) for a in A)
        c_p = min(pred.clearance(a) for a in Ap)
        log(f"  rho {rho:g}: {r.nit} iterations, min clearance target {c_t:.2f} mm, predicted {c_p:.2f} mm "
            f"({time.perf_counter() - t0:.0f} s)")
        # targets keep a little more than the margin: the plan check also samples between frames
        if c_t >= margin + buffer - 0.1 and c_p >= margin:
            break
    return A0 + unpack(p), {"seconds": time.perf_counter() - t0, "evaluations": stats["evals"], "knots": m,
                            "rho": rho}


# ---------------------------------------------------------------------------------------------- comparison
def evaluate(name, heads, yaws, model, kin_auto, pred, envs):
    """Daemon IK -> predicted measured joints -> clearance of targets and predicted poses per geometry."""
    Q = np.array([kin_auto.ik(h, y) for h, y in zip(heads, yaws)])
    ok_ik = np.all(np.isfinite(Q), axis=1)
    in_limits = np.array([Kinematics.within_limits(q) for q in Q])
    Qp = model.predict(np.where(np.isfinite(Q), Q, 0.0), DT)
    A = np.array([axes_of(h, q[0]) for h, q in zip(heads, Q)])
    Ap = np.array([pred.sk.fk(qp[1:], a)[0] for qp, a in zip(Qp, A)])
    pred_in_limits = np.array([Kinematics.within_limits(q) for q in Qp])
    out = {"name": name, "axes": A, "body_yaw": Q[:, 0], "pred_axes": Ap, "pred_body_yaw": Qp[:, 0],
           "ik_ok": bool(ok_ik.all()), "joint_limits_ok": bool(in_limits.all()),
           "problems": [f"IK fails on {int((~ok_ik).sum())} frames"] * int(not ok_ik.all())
           + [f"targets outside joint limits on {int((~in_limits).sum())} frames"] * int(not in_limits.all())
           + [f"predicted joints outside limits on {int((~pred_in_limits).sum())} frames"] * int(not pred_in_limits.all())
           + [f"FK of the prediction fails on {int(np.isnan(Ap[:, 0]).sum())} frames"] * int(np.isnan(Ap).any())}
    for g, env in envs.items():
        out[f"target_{g}"] = np.array([env.clearance_body(pose_of(a), witness=False) for a in A])
        out[f"pred_{g}"] = np.array([env.clearance_body(pose_of(a), witness=False) if np.all(np.isfinite(a))
                                     else np.nan for a in Ap])
    return out


def speeds(heads, yaws):
    from scipy.spatial.transform import Rotation

    lin = np.linalg.norm(np.diff(heads[:, :3, 3], axis=0), axis=1) / DT
    rot = np.array([Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude() for a, b in zip(heads, heads[1:])]) / DT
    yaw = np.abs(np.diff(yaws)) / DT
    return np.array([lin.max(), rot.max(), yaw.max()])


def expressiveness(ref, other):
    """Per head axis (body frame) and body yaw: velocity correlation, amplitude ratio, peak lag (ms)."""
    X = np.column_stack([ref["axes"] * SCALE, np.degrees(ref["body_yaw"])])
    Y = np.column_stack([other["axes"] * SCALE, np.degrees(other["body_yaw"])])
    out = {}
    for k, a in enumerate(AXES + ("body_yaw",)):
        vx, vy = np.gradient(X[:, k], DT), np.gradient(Y[:, k], DT)
        corr = float(np.corrcoef(vx, vy)[0, 1]) if vx.std() > 1e-9 and vy.std() > 1e-9 else 1.0
        amp = float(np.ptp(Y[:, k]) / np.ptp(X[:, k])) if np.ptp(X[:, k]) > 1e-9 else 1.0
        lags = np.arange(-15, 16)
        xc = [np.dot(vx[max(0, -L):len(vx) - max(0, L)], vy[max(0, L):len(vy) - max(0, -L)]) for L in lags]
        out[a] = {"vel_corr": corr, "amplitude_ratio": amp, "peak_lag_ms": float(lags[int(np.argmax(xc))] * DT * 1e3),
                  "range": float(np.ptp(X[:, k]))}
    return out


def deviation(ref, other):
    d = (other["axes"] - ref["axes"]) * SCALE
    lin = np.linalg.norm(d[:, :3], axis=1)
    ang = np.array([math.degrees(np.linalg.norm(xyzrpy_from_pose(np.linalg.inv(pose_of(a)) @ pose_of(b))[3:]))
                    for a, b in zip(ref["axes"], other["axes"])])
    modified = (lin > 1e-2) | (ang > 1e-2) | (np.abs(other["body_yaw"] - ref["body_yaw"]) > 1e-6)
    visible = (lin > 1.0) | (ang > 1.0)
    return {"max_mm": float(lin.max()), "max_deg": float(ang.max()), "ticks_modified": int(modified.sum()),
            "ticks_over_1mm_1deg": int(visible.sum()), "modified": modified}


def git_rev():
    rev = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no", "--", "experiments/07_trajectory_optimisation/optimize_trajectory.py",
                            "experiments/03_lag_tracking/overshoot_model.py", "reachy_collision"], cwd=ROOT, capture_output=True,
                           text=True).stdout.strip()
    return rev + ("-dirty" if dirty else "")


def export(path, move, heads, yaws, antennas, clearance, modified, env, margin, method):
    def num(x, nd=6):
        return round(float(x), nd)

    frames = [{"t": num(k * DT, 4), "head": [[num(v) for v in row] for row in h], "body_yaw": num(y),
               "antennas": [num(v) for v in (a if a is not None else (0.0, 0.0))],
               "clearance_mm": math.floor(float(c) * 100) / 100, "modified": bool(m)}
              for k, (h, y, a, c, m) in enumerate(zip(heads, yaws, antennas, clearance, modified))]
    doc = {"schema": "reachy-collision-trajectory/1", "move": move.name, "source": move.source, "kind": "filtered",
           "known_hit": move.name in KNOWN_HITS, "filter": {"margin_mm": margin, "geometry": env.pin["profile"],
                                         "geometry_hash": env.pin["sha256"], "git": git_rev(), "method": method},
           "rate_hz": 50, "frames": frames}
    Path(path).write_text(json.dumps(doc, separators=(",", ":")))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("move")
    ap.add_argument("--geometry", default="rim60")
    ap.add_argument("--margin", type=float, default=3.0)
    ap.add_argument("--knot-s", type=float, default=0.1)
    ap.add_argument("--vel-weight", type=float, default=0.02, help="s^2: weight of the velocity deviation")
    ap.add_argument("--yaw-weight", type=float, default=10.0)
    ap.add_argument("--out", default=str(ROOT / "demo/s0"))
    args = ap.parse_args()

    from demo.live_core import run_filter
    from demo.play_filtered import FILTER_SPEED_FACTOR, LIBRARY_SPEED_CAPS
    from reachy_collision.moves import load_move

    move = load_move(args.move)
    n = len(move)
    model = TrackingModel.load()
    kin_auto = Kinematics()
    envs = {args.geometry: Envelope(args.geometry), "pollen-coarse": Envelope("pollen-coarse")}

    # Original: body-frame axes at the body yaw the daemon resolves (kept fixed through the optimisation).
    by = np.array([kin_auto.ik(h, y)[0] for h, y in zip(move.head, move.body_yaw)])
    A0 = np.array([axes_of(h, b) for h, b in zip(move.head, by)])
    pred = Predictor(model, n, args.geometry)
    print(f"{args.move}: {n} frames, {move.t[-1]:.2f} s; optimising ({args.geometry}, {args.margin:g} mm)")
    A, info = optimise(A0, pred, args.margin, knot_s=args.knot_s, vel_weight=args.vel_weight,
                       yaw_weight=args.yaw_weight)
    heads_opt = np.array([body_to_world(pose_of(a), b) for a, b in zip(A, by)])

    poses, yaws, _, backend, _ = run_filter(move, "pollen-coarse", 8.0)
    runs = {"original": (move.head, move.body_yaw), "per-tick filter": (np.array(poses), np.array(yaws)),
            "optimised": (heads_opt, move.body_yaw)}
    ev = {k: evaluate(k, h, y, model, kin_auto, pred, envs) for k, (h, y) in runs.items()}
    ref = ev["original"]
    caps_lib = np.array(LIBRARY_SPEED_CAPS)
    caps_rel = speeds(move.head, move.body_yaw) * FILTER_SPEED_FACTOR
    table = {}
    for k, e in ev.items():
        dev = deviation(ref, e)
        sp = speeds(*runs[k])
        ex = expressiveness(ref, e)
        moving = [a for a in ex if ex[a]["range"] > (2.0 if a in ("x", "y", "z") else 2.0)]
        table[k] = {
            "min_target_mm": {g: float(np.min(e[f"target_{g}"])) for g in envs},
            "min_predicted_mm": {g: float(np.nanmin(e[f"pred_{g}"])) for g in envs},
            "ticks_modified": dev["ticks_modified"], "ticks_over_1mm_1deg": dev["ticks_over_1mm_1deg"], "ticks": n, "max_dev_mm": dev["max_mm"], "max_dev_deg": dev["max_deg"],
            "speeds": sp.tolist(), "within_library_caps": bool(np.all(sp <= caps_lib)),
            "within_1.25x_original": bool(np.all(sp <= caps_rel * (1 + 1e-9))),
            "ik_ok": e["ik_ok"], "joint_limits_ok": e["joint_limits_ok"], "problems": e["problems"],
            "vel_corr_mean": float(np.mean([ex[a]["vel_corr"] for a in moving])),
            "vel_corr_min": float(np.min([ex[a]["vel_corr"] for a in moving])),
            "amplitude_ratio": {a: ex[a]["amplitude_ratio"] for a in moving},
            "max_peak_lag_ms": float(max(abs(ex[a]["peak_lag_ms"]) for a in moving)), "per_axis": ex}
        e["modified"] = dev["modified"]
    g = args.geometry
    print(f"optimisation: {info['seconds']:.0f} s, {info['evaluations']} evaluations, {info['knots']} knots x 6 axes; "
          f"per-tick filter backend {backend}")
    print(f"{'':16s} {'min target':>22s} {'min predicted':>22s} {'modified':>9s} {'max dev':>14s} "
          f"{'vel corr':>13s} {'peak lag':>8s}  amplitude ratios (modified: any change; in brackets > 1 mm or 1°)")
    for k, r in table.items():
        print(f"{k:16s} {r['min_target_mm'][g]:6.1f} {g} {r['min_target_mm']['pollen-coarse']:6.1f} coarse "
              f"{r['min_predicted_mm'][g]:6.1f} {g} {r['min_predicted_mm']['pollen-coarse']:6.1f} coarse "
              f"{100 * r['ticks_modified'] / n:3.0f} % ({100 * r['ticks_over_1mm_1deg'] / n:2.0f} %) {r['max_dev_mm']:5.1f} mm {r['max_dev_deg']:4.1f}° "
              f"{r['vel_corr_mean']:.2f} (≥{r['vel_corr_min']:.2f}) {r['max_peak_lag_ms']:5.0f} ms  "
              + " ".join(f"{a} {v:.2f}" for a, v in r["amplitude_ratio"].items())
              + "".join(f"  [{x}]" for x in r["problems"])
              + ("" if r["within_library_caps"] else "  ABOVE LIBRARY CAPS")
              + ("" if r["within_1.25x_original"] else "  FASTER THAN 1.25x ORIGINAL"))
    opt = table["optimised"]
    ok = (opt["min_target_mm"][g] >= args.margin and opt["min_predicted_mm"][g] >= args.margin and opt["ik_ok"]
          and opt["joint_limits_ok"] and opt["within_library_caps"] and opt["within_1.25x_original"])
    res_dir = ROOT / "experiments/07_trajectory_optimisation/results"
    summary = {"move": args.move, "geometry": g, "margin_mm": args.margin, "knot_s": args.knot_s,
               "vel_weight": args.vel_weight, "yaw_weight": args.yaw_weight, "optimisation": info,
               "per_tick_filter": {"geometry": "pollen-coarse", "margin_mm": 8.0, "backend": backend},
               "table": {k: {kk: vv for kk, vv in r.items()} for k, r in table.items()}, "accepted": ok}
    (res_dir / f"optimisation_{args.move}.json").write_text(json.dumps(summary, indent=1) + "\n")
    np.savez_compressed(res_dir / f"optimisation_{args.move}.npz", t=move.t,
                        **{f"{k}_{f}": e[f] for k, e in ev.items() for f in
                           ("axes", "body_yaw", "pred_axes", "pred_body_yaw", f"target_{g}", f"pred_{g}",
                            "target_pollen-coarse", "pred_pollen-coarse")})
    if not ok:
        print("NOT EXPORTED: the optimised move fails a check")
        return 1
    method = (f"offline whole-trajectory optimisation (experiments/07_trajectory_optimisation/optimize_trajectory.py): cubic B-spline correction "
              f"per body-frame head axis, knots {args.knot_s:g} s; clearance >= {args.margin:g} mm ({g}) on targets "
              f"and on measured poses predicted by experiments/03_lag_tracking/results/overshoot_model.json")
    path = Path(args.out) / f"{args.move}.optimized.json"
    export(path, move, heads_opt, move.body_yaw, move.antennas, ev["optimised"][f"target_{g}"],
           ev["optimised"]["modified"], envs[g], args.margin, method)
    # The live UI's own checks on the exported file (schema, speeds, every frame and segment).
    from demo.live_core import SIMPLE, Settings, default_clearance, prepare

    try:
        plan = prepare(Settings(args.move, True, optimized=True, **SIMPLE), move, default_clearance(SIMPLE["geometry"]),
                       optimized_dir=args.out, clearance_factory=default_clearance)
    except Exception as e:
        path.unlink()
        print(f"NOT EXPORTED: the live UI's plan check refuses it ({e})")
        return 1
    print(f"wrote {path}; live UI plan check passed (pollen-coarse threshold {plan.plan_threshold_mm:.1f} mm)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
