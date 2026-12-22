"""Tracking model of the real robot at 1x: measured joints as a function of the daemon's joint targets.

Fitted on the live UI logs (``logs/ui/*.jsonl``, simple page, 1x): every telemetry sample holds the
daemon's current joint targets (``target_head_joints``: body yaw, then the 6 Stewart motors, i.e. the IK of
the commanded pose) and the measured joints. Per motor, a dead time ``d`` then a second-order lag
(natural frequency ``w``, damping ``z``):

    q'' = w^2 (q_target(t - d) - q) - 2 z w q'

A motor with z < 1 overshoots its target after a fast stroke; joint 0 is the body yaw, so its fit is the
body-yaw lag seen live. A static, pose-dependent offset of the six Stewart motors (load, compliance) is then
fitted as an affine map of the lagged joints: q_pred = lag(q) + K lag(q) + b. The predicted measured pose is the forward kinematics of the predicted joints, and
its clearance is taken with the predicted body yaw, as the live monitor does with measured poses.
Samples whose measured clearance (pollen-coarse, as logged) is below 0 mm are left out of the fit: there
the head is pressed against the shell and does not follow its motors' targets.

The model is linear and time-invariant per motor, so the optimiser uses it as matrices
(``TrackingModel.matrices``).

    python experiments/03_lag_tracking/overshoot_model.py      # fit, report, write experiments/03_lag_tracking/results/overshoot_model.json
"""

from __future__ import annotations

import argparse
from datetime import datetime
import glob
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import cont2discrete, lfilter

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

JOINTS = ("body_yaw", "stewart_1", "stewart_2", "stewart_3", "stewart_4", "stewart_5", "stewart_6")
MODEL_PATH = ROOT / "experiments/03_lag_tracking/results/overshoot_model.json"
GRID = 0.01  # s, resampling of the logs
SUB = 5  # integration substeps per sample
CONTACT_MM = 0.0  # measured clearance below this: in contact, left out of the fit


def simulate(u, dt, d, w, z, y0=None):
    """Response to the input ``u`` (n,) or (n, k) sampled at dt, starting at rest on u[0] (or y0).

    Dead time by linear interpolation of the input, then the second-order lag discretised (zero-order
    hold) on SUB substeps per sample."""
    u = np.asarray(u, float)
    squeeze = u.ndim == 1
    if squeeze:
        u = u[:, None]
    n = len(u)
    h = dt / SUB
    src = np.clip((np.arange(n * SUB) * h - d) / dt, 0, n - 1)
    i0 = np.floor(src).astype(int)
    i1 = np.minimum(i0 + 1, n - 1)
    f = (src - i0)[:, None]
    ud = (1 - f) * u[i0] + f * u[i1]
    y0 = u[0] if y0 is None else np.broadcast_to(np.asarray(y0, float), u[0].shape)
    b, a, _ = cont2discrete(([w * w], [1, 2 * z * w, w * w]), h, "zoh")
    y = y0 + lfilter(np.ravel(b), a, ud - y0, axis=0)
    out = y[::SUB]
    return out[:, 0] if squeeze else out


def overshoot(z):
    """Step overshoot of a second-order lag (fraction)."""
    return math.exp(-math.pi * z / math.sqrt(1 - z * z)) if z < 1 else 0.0


class TrackingModel:
    def __init__(self, params, K=None, b=None):
        self.params = params  # joint -> {"d", "w", "z"}
        self.K = np.zeros((6, 6)) if K is None else np.asarray(K, float)  # static Stewart coupling
        self.b = np.zeros(6) if b is None else np.asarray(b, float)

    @classmethod
    def load(cls, path=MODEL_PATH):
        doc = json.loads(Path(path).read_text())
        return cls(doc["joints"], doc["static"]["K"], doc["static"]["b"])

    def lag(self, q, dt, y0=None):
        y0 = [None] * 7 if y0 is None else y0
        return np.column_stack([simulate(q[:, k], dt, **self.params[j], y0=y0[k]) for k, j in enumerate(JOINTS)])

    def static(self, lagged):
        out = np.array(lagged, float, copy=True)
        out[:, 1:] += lagged[:, 1:] @ self.K.T + self.b
        return out

    def predict(self, q, dt, y0=None):
        """Predicted measured joints (n, 7) for joint targets (n, 7) sampled at dt."""
        return self.static(self.lag(q, dt, y0))

    def matrices(self, n, dt):
        """Per joint H (n, n): lagged = u[0] + H @ (u - u[0]) (rest on the first frame)."""
        eye = np.eye(n)
        eye[0] = 0.0
        return [simulate(eye, dt, **self.params[j], y0=0.0) for j in JOINTS]


class StewartKinematics:
    """Head pose in the body frame (x, y, z, roll, pitch, yaw) <-> the six Stewart joints (daemon IK)."""

    def __init__(self):
        from reachy_collision.kinematics import Kinematics
        from reachy_collision.frames import pose_from_xyzrpy

        self.kin = Kinematics(automatic_body_yaw=False)
        self.pose = lambda a: pose_from_xyzrpy(*a)

    def ik(self, a):
        return self.kin.ik(self.pose(a), 0.0)[1:]

    def jac(self, a, q=None, eps=1e-6):
        q = self.ik(a) if q is None else q
        J = np.empty((6, 6))
        for i in range(6):
            b = np.array(a, float)
            b[i] += eps
            J[:, i] = (self.ik(b) - q) / eps
        return J

    def fk(self, q, seed, iters=20, tol=1e-9):
        """(axes, Jacobian dq/daxes there) with ik(axes) = q: damped Newton from ``seed``; NaN if it fails."""
        x = np.array(seed, float)
        r = self.ik(x) - q
        for _ in range(iters):
            J = self.jac(x, r + q)
            if not np.all(np.isfinite(J)):
                break
            step = np.linalg.lstsq(J, r, rcond=None)[0]
            for _ in range(8):  # backtracking: stay inside the IK domain and decrease the residual
                y = x - step
                ry = self.ik(y) - q
                if np.all(np.isfinite(ry)) and np.linalg.norm(ry) < np.linalg.norm(r):
                    break
                step = step / 2
            else:
                break
            x, r = y, ry
            if np.max(np.abs(r)) < tol:
                return x, self.jac(x, r + q)
        if np.all(np.isfinite(r)) and np.max(np.abs(r)) < 1e-6:
            return x, self.jac(x, r + q)
        return np.full(6, np.nan), np.full((6, 6), np.nan)


def load_run(path):
    """100 Hz series from one UI log: joint targets (held between samples), measured joints, clearance."""
    rows = [json.loads(line) for line in open(path)]
    states = [r for r in rows if r["event"] == "state"]
    t = np.array([datetime.fromisoformat(s["measured"]["timestamp"].replace("Z", "+00:00")).timestamp()
                  for s in states])
    order = np.argsort(t, kind="stable")
    keep = np.r_[True, np.diff(t[order]) > 1e-4]
    states, t = [states[i] for i in order[keep]], t[order][keep]
    tq = np.array([s["measured"]["target_head_joints"] for s in states], float)
    mq = np.array([s["measured"]["head_joints"] for s in states], float)
    g = np.arange(t[0], t[-1], GRID)
    idx = np.clip(np.searchsorted(t, g, side="right") - 1, 0, len(t) - 1)
    return {"path": Path(path).name, "t": g - g[0], "target": tq[idx],
            "measured": np.column_stack([np.interp(g, t, mq[:, k]) for k in range(7)]),
            "clearance": np.interp(g, t, [s["clearance_mm"] for s in states]), "states": states,
            "state_t": t - g[0]}


def runs_for(moves, page="simple"):
    out = []
    for m in moves:
        for p in sorted(glob.glob(str(ROOT / f"logs/ui/*_{m}_o[nf]*.jsonl"))):
            rows = [json.loads(line) for line in open(p)]
            if (rows[0].get("page") == page and rows[0].get("speed") == 1.0
                    and sum(r["event"] == "state" for r in rows) > 100):
                out.append(p)
    return out


def _residual(runs, k, p):
    d, w, z = p
    return np.concatenate([(simulate(r["target"][:, k], GRID, d, w, z, y0=r["measured"][0, k]) - r["measured"][:, k])
                           [r["clearance"] >= CONTACT_MM] for r in runs])


def fit_joint(runs, k):
    starts = [(d0, 20.0, z0) for d0 in (0.02, 0.06) for z0 in (0.5, 1.0)]
    fits = [least_squares(lambda p: _residual(runs, k, p), s, bounds=([0, 2, 0.1], [0.3, 80, 2.0])) for s in starts]
    return dict(zip("dwz", map(float, min(fits, key=lambda r: r.cost).x)))


def fit_static(runs, params, ridge=1e-3):
    """K, b of the static Stewart offset: measured - lag(target) ~ K lag(target) + b (out of contact)."""
    lag = TrackingModel(params)
    X, Y = [], []
    for r in runs:
        q = lag.lag(r["target"], GRID, r["measured"][0])
        free = r["clearance"] >= CONTACT_MM
        X.append(np.column_stack([q[:, 1:], np.ones(len(q))])[free])
        Y.append((r["measured"] - q)[free][:, 1:])
    X, Y = np.vstack(X), np.vstack(Y)
    W = np.linalg.solve(X.T @ X + ridge * np.eye(X.shape[1]), X.T @ Y)
    return W[:6].T, W[6]


def joint_scores(runs, model):
    """Held-out RMS per joint [deg]: target as measured, lag only, lag + static."""
    rows = {j: {"naive": [], "lag": [], "full": []} for j in JOINTS}
    for r in runs:
        free = r["clearance"] >= CONTACT_MM
        lag = model.lag(r["target"], GRID, r["measured"][0])
        full = model.static(lag)
        for k, j in enumerate(JOINTS):
            for key, q in (("naive", r["target"]), ("lag", lag), ("full", full)):
                rows[j][key].append((q[:, k] - r["measured"][:, k])[free])
    out = {}
    for j, d in rows.items():
        spread = np.concatenate([(r["measured"][:, JOINTS.index(j)] - r["measured"][:, JOINTS.index(j)].mean())
                                 [r["clearance"] >= CONTACT_MM] for r in runs])
        rms = {k: float(np.degrees(np.sqrt(np.mean(np.concatenate(v) ** 2)))) for k, v in d.items()}
        rms["r2"] = 1 - (rms["full"] / float(np.degrees(np.sqrt(np.mean(spread ** 2))))) ** 2
        out[j] = rms
    return out


def playback_window(r):
    """Grid mask of the move itself (from the first to the last tick, + 0.3 s), from the run log."""
    rows = [json.loads(line) for line in open(ROOT / "logs/ui" / r["path"])]
    ticks = [x["scheduled"] for x in rows if x["event"] == "tick"]
    received = np.array([s["received"] for s in r["states"]])
    t_local = np.interp(r["t"], r["state_t"], received)
    return (t_local >= ticks[0]) & (t_local <= ticks[-1] + 0.3)


def clearance_check(runs, model, env, step=2):
    """During playback: measured clearance (pollen-coarse, as logged) vs the commanded and the predicted pose."""
    from reachy_collision.frames import world_to_body, xyzrpy_from_pose

    sk = StewartKinematics()
    out = []
    for r in runs:
        q_pred = model.predict(r["target"], GRID, r["measured"][0])
        idx = np.clip(np.searchsorted(r["state_t"], r["t"], side="right") - 1, 0, len(r["states"]) - 1)
        rows = np.where(playback_window(r))[0][::step]
        c_tgt, c_pred, c_mea = [], [], []
        for i in rows:
            s = r["states"][idx[i]]["measured"]
            a = xyzrpy_from_pose(world_to_body(np.array(s["target_head_pose"]["m"], float).reshape(4, 4),
                                               s["target_body_yaw"]))
            ap, _ = sk.fk(q_pred[i, 1:], a)
            c_tgt.append(env.clearance_body(sk.pose(a), witness=False))
            c_pred.append(env.clearance_body(sk.pose(ap), witness=False) if np.all(np.isfinite(ap)) else np.nan)
            c_mea.append(r["clearance"][i])
        c_tgt, c_pred, c_mea = map(np.array, (c_tgt, c_pred, c_mea))
        free = c_mea >= CONTACT_MM
        k = int(np.argmin(c_mea))
        out.append({"run": r["path"], "min_measured": float(c_mea.min()), "min_predicted": float(np.nanmin(c_pred)),
                    "min_target": float(c_tgt.min()), "predicted_at_measured_min": float(c_pred[k]),
                    "fk_failures": int(np.isnan(c_pred).sum()),
                    "rms_pred_free": float(np.sqrt(np.nanmean((c_pred - c_mea)[free] ** 2))),
                    "rms_target_free": float(np.sqrt(np.mean((c_tgt - c_mea)[free] ** 2)))})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--moves", nargs="+", default=["dying1", "headbanger_combo"])
    ap.add_argument("--hold-out", nargs="+", default=["20261217-175"], help="log name prefixes held out for validation")
    args = ap.parse_args()
    from reachy_collision import Envelope

    runs = [load_run(p) for p in runs_for(args.moves)]
    held = [r for r in runs if r["path"].startswith(tuple(args.hold_out))]
    train = [r for r in runs if r not in held] or runs
    print(f"{len(train)} training runs, {len(held)} held-out runs: {', '.join(r['path'] for r in held)}")
    params = {j: fit_joint(train, k) for k, j in enumerate(JOINTS)}
    K, b = fit_static(train, params)
    model = TrackingModel(params, K, b)
    report = joint_scores(held or train, model)
    for j in JOINTS:
        p, h = params[j], report[j]
        print(f"{j:9s} dead time {p['d'] * 1e3:3.0f} ms, w {p['w']:4.1f} rad/s, damping {p['z']:.2f} "
              f"(step overshoot {100 * overshoot(p['z']):2.0f} %); held-out RMS: target as measured {h['naive']:5.2f} deg, "
              f"lag {h['lag']:5.2f}, lag + static {h['full']:5.2f} (R2 {h['r2']:.3f})")
    checks = clearance_check(held or train, model, Envelope("pollen-coarse"))
    for c in checks:
        print(f"  {c['run']} (playback): min clearance measured {c['min_measured']:5.1f} mm, predicted "
              f"{c['min_predicted']:6.1f}, commanded {c['min_target']:6.1f}; RMS vs measured out of contact: "
              f"predicted {c['rms_pred_free']:.1f}, commanded {c['rms_target_free']:.1f}; FK failures {c['fk_failures']}")
    MODEL_PATH.parent.mkdir(exist_ok=True)
    MODEL_PATH.write_text(json.dumps({
        "model": "per motor: dead time + second-order lag, joint targets -> measured joints, 1x; joint 0 is the "
                 "body yaw; then a static affine offset of the Stewart joints: q += K q + b",
        "joints": params, "static": {"K": K.tolist(), "b": b.tolist()}, "fit_held_out_rms_deg": report,
        "clearance_check_pollen_coarse": checks, "contact_mm_excluded_below": CONTACT_MM,
        "training_runs": [r["path"] for r in train], "held_out_runs": [r["path"] for r in held]}, indent=1) + "\n")
    print(f"wrote {MODEL_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
