"""Rod model recalibration after the filter-v2 retest (docs/stewart_rods.md, docs/filter_v2.md).

1. Refit the per-motor tracking model on every 1x simple-page run (150 runs), holding out the four v2-retest
   runs of dance2 and side_to_side_sway -> experiments/06_rods/results/overshoot_model_rods.json (used for the rods only; the
   head channel keeps experiments/03_lag_tracking/results/overshoot_model.json, on which its regional biases were calibrated).
2. For every run with a rod label, the rim-lip centre-line distance c(t) of the closest rod and its approach
   speed v(t) = -dc/dt (mm/s, 100 Hz, over the preceding 100 ms), on the MEASURED pose and on the pose
   PREDICTED from the logged joint targets with the refitted model.
3. Speed-dependent contact criterion, first form: a rod touches when c < R + tau * v; grid search of
   (R, tau) for the largest label margin, on predicted (what the filter sees) and on measured. Filter v2 with
   it still touched on the robot (2026-12-17, 23:25): the robot approached the lip 1.2-2x faster than
   predicted, and the shaping had slowed the predicted approach only at the closest point.
4. Second form, used now (reachy_collision.filter_v2.ROD_CONTACT_*): an approach-speed cap near the lip,
   contact when c < min(cap, tau * (v - vcap)), v being the largest approach speed over the last 100 ms. It is
   checked on the same runs plus the retest runs (dance3 v2 now counts as a rod hit).

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rod_recalibrate.py [--refit]   # -> experiments/06_rods/results/rod_recalibration.{json,txt}
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/03_lag_tracking"))
sys.path.insert(0, str(ROOT / "experiments/05_filter_v2"))

ROD_MODEL = ROOT / "experiments/06_rods/results/overshoot_model_rods.json"
HELD_OUT = ("20261217-224022", "20261217-224044", "20261217-224127", "20261217-224140")
ROD_HIT = ("dance2", "side_to_side_sway")  # every run, original, v1 and v2 (operator labels)
ROD_CLEAR = ("curious1", "downcast1", "yes1", "no1", "cheerful1", "welcoming2", "laughing2", "understanding2",
             "thoughtful2", "simple_nod", "yeah_nod", "amazed1")
WEAK_CLEAR = ("dance3_on", "dance3_off")  # v1 "shell only"; the original: head contact, rods not reported
HIT_RUNS = ("dance3_v2",)  # retest of 23:27: "only the rods now, slightly, at the back"
FIT_MOVES = ROD_HIT + ROD_CLEAR + ("dance3", "lonely1", "fear1", "side_peekaboo", "helpful1", "scared1", "irritated2",
                                   "dying1", "headbanger_combo", "waiting", "mini-deep-sleep")


def runs(moves):
    out = []
    for m in moves:
        for p in sorted(glob.glob(str(ROOT / f"logs/ui/*_{m}_*.jsonl"))):
            if not p.endswith(("_on.jsonl", "_off.jsonl", "_v2.jsonl", "_opt.jsonl")):
                continue
            rows = [json.loads(line) for line in open(p)]
            if rows[0].get("page") == "simple" and rows[0].get("speed") == 1.0 and sum(
                    r["event"] == "state" for r in rows) > 100 and any(r["event"] == "tick" for r in rows):
                out.append(p)
    return out


def refit():
    import overshoot_model as om

    paths = runs(FIT_MOVES)
    held = [p for p in paths if os.path.basename(p).startswith(HELD_OUT)]
    train = [om.load_run(p) for p in paths if p not in held]
    ho = [om.load_run(p) for p in held]
    params = {j: om.fit_joint(train, k) for k, j in enumerate(om.JOINTS)}
    K, b = om.fit_static(train, params)
    model = om.TrackingModel(params, K, b)
    rep, old = om.joint_scores(ho, model), om.joint_scores(ho, om.TrackingModel.load())
    ROD_MODEL.write_text(json.dumps({
        "model": "as experiments/03_lag_tracking/results/overshoot_model.json, refitted on every 1x simple-page run (experiments/06_rods/rod_recalibrate.py); "
                 "used by filter v2 for the Stewart rods only",
        "joints": params, "static": {"K": K.tolist(), "b": b.tolist()},
        "held_out_rms_deg": {j: {"refit": rep[j]["full"], "head_model": old[j]["full"]} for j in om.JOINTS},
        "training_runs": [r["path"] for r in train], "held_out_runs": [os.path.basename(p) for p in held]},
        indent=1) + "\n")
    return rep, old


def series(ts, C, dt=0.01):
    ts, C = np.asarray(ts), np.asarray(C)
    g = np.arange(ts[0], ts[-1], dt)
    Cg = np.column_stack([np.interp(g, ts, C[:, i]) for i in range(C.shape[1])])
    V = -np.gradient(Cg, dt, axis=0)
    V = np.where(Cg < 12.0, V, 0.0)  # as filter_v2.ROD_SPEED_BAND_MM
    W = int(round(0.1 / dt))
    Vmax = np.array([np.max(V[max(0, k - W):k + 1], axis=0) for k in range(len(g))])  # approach speed, last 100 ms
    return Cg, np.maximum(Vmax, 0.0)


def job(path):
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.rod_lip import RodLip
    import overshoot_model as om
    from v2_calibrate import _m

    kin, L = Kinematics(automatic_body_yaw=False), RodLip()
    rows = [json.loads(line) for line in open(path)]
    ticks = [r["scheduled"] for r in rows if r["event"] == "tick"]
    run = om.load_run(path)
    q = om.TrackingModel.load(ROD_MODEL).predict(run["target"], 0.01, run["measured"][0])
    rec = np.array([s["received"] for s in run["states"]])
    tl = np.interp(run["t"], run["state_t"], rec)
    idx = np.clip(np.searchsorted(run["state_t"], run["t"], side="right") - 1, 0, len(run["states"]) - 1)
    pt, pc, mt, mc = [], [], [], []
    prev = None
    for i in np.where((tl >= ticks[0]) & (tl <= ticks[-1] + 0.3))[0]:
        s = run["states"][idx[i]]["measured"]
        seed = world_to_body(_m(s["target_head_pose"]), s["target_body_yaw"])
        F = kin.fk(np.r_[0.0, q[i, 1:]], prev if prev is not None else seed)
        if np.all(np.isfinite(F)):
            r = L.per_rod(F, q[i, 1:])
            if r is not None:
                pt.append(tl[i] - ticks[0])
                pc.append(r[0])
                prev = F
    for r in rows:
        if r["event"] == "state" and ticks[0] <= r["received"] <= ticks[-1] + 0.3:
            m = r["measured"]
            T = world_to_body(_m(m["head_pose"]), m["body_yaw"])
            res = L.per_rod(T, np.array(m["head_joints"][1:], float))
            if res is not None:
                mt.append(r["received"] - ticks[0])
                mc.append(res[0])
    out = {}
    for key, ts, C in (("predicted", pt, pc), ("measured", mt, mc)):
        Cg, V = series(ts, C)
        out[key] = (Cg, V)
    return os.path.basename(path)[:-6], out


def score(Cg, V, R, tau):
    """min over time and rods of c - R - tau v (< 0: contact)."""
    return float(np.min(Cg - R - tau * V))


def fit(data, which):
    best = None
    for R in np.arange(0.0, 6.01, 0.05):
        for tau in np.arange(0.0, 0.1001, 0.0025):
            hit = [-score(*d[which], R, tau) for n, d in data.items() if n.split("_", 1)[1].rsplit("_", 1)[0] in ROD_HIT]
            clr = [score(*d[which], R, tau) for n, d in data.items() if n.split("_", 1)[1].rsplit("_", 1)[0] in ROD_CLEAR]
            m = min(min(hit), min(clr))
            if best is None or m > best[0]:
                best = (m, float(R), float(tau))
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--refit", action="store_true")
    args = ap.parse_args()
    lines = []
    if args.refit or not ROD_MODEL.exists():
        rep, old = refit()
        lines.append("held-out joint RMS (v2 retest runs), refit / head model [deg]: " + ", ".join(
            f"{j} {rep[j]['full']:.1f}/{old[j]['full']:.1f}" for j in rep))
    paths = runs(ROD_HIT + ROD_CLEAR + ("dance3",))
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        data = dict(ex.map(job, paths))
    fits = {w: fit({n: d for n, d in data.items() if not n.endswith(WEAK_CLEAR)}, w) for w in ("predicted", "measured")}
    for w, (m, R, tau) in fits.items():
        lines.append(f"{w}: contact when c < R + tau v with R = {R:.2f} mm, tau = {tau * 1e3:.1f} ms (label margin {m:.2f} mm)")
    lines.append("run: min centre-line [mm] and approach speed there [mm/s], measured | predicted; score c - R - tau v "
                 "(predicted fit)")
    m, R, tau = fits["predicted"]
    mm, Rm, taum = fits["measured"]
    table = {}
    for n, d in sorted(data.items()):
        mv = n.split("_", 1)[1].rsplit("_", 1)[0]
        lab = "ROD HIT" if mv in ROD_HIT else "clear" if mv in ROD_CLEAR else "shell only (weak)"
        row = {}
        for w in ("measured", "predicted"):
            Cg, V = d[w]
            k = np.unravel_index(np.argmin(Cg), Cg.shape)
            row[w] = {"min_mm": float(Cg[k]), "speed_mm_s": float(V[k]), "rod": int(k[1]) + 1}
        row["score_predicted"] = score(*d["predicted"], R, tau)
        row["score_measured"] = score(*d["measured"], Rm, taum)
        table[n] = {"label": lab, **row}
        lines.append(f"  {n:38s} {lab:17s} meas {row['measured']['min_mm']:5.2f} @ {row['measured']['speed_mm_s']:4.0f} "
                     f"(rod {row['measured']['rod']}) | pred {row['predicted']['min_mm']:5.2f} @ "
                     f"{row['predicted']['speed_mm_s']:4.0f} | score pred {row['score_predicted']:+.2f} meas "
                     f"{row['score_measured']:+.2f}")
    from reachy_collision.filter_v2 import ROD_CONTACT_CAP_MM, ROD_CONTACT_STATIC_MM, ROD_CONTACT_TAU_S, ROD_CONTACT_VCAP_MM_S

    def cap_score(Cg, V):
        need = ROD_CONTACT_STATIC_MM + np.minimum(ROD_CONTACT_TAU_S * np.maximum(V - ROD_CONTACT_VCAP_MM_S, 0.0),
                                                  ROD_CONTACT_CAP_MM)
        return float(np.min(Cg - need))

    lines.append(f"second form (filter v2 now): contact when c < min({ROD_CONTACT_CAP_MM:g}, {ROD_CONTACT_TAU_S:g} s x "
                 f"(v - {ROD_CONTACT_VCAP_MM_S:g} mm/s)), predicted poses; max predicted approach speed within 8 mm")
    worst = {"hit": (-np.inf, ""), "clear": (np.inf, "")}
    for n, d in sorted(data.items()):
        mv = n.split("_", 1)[1].rsplit("_", 1)[0]
        hit = mv in ROD_HIT or n.endswith(HIT_RUNS)
        clear = mv in ROD_CLEAR
        Cg, V = d["predicted"]
        sc = cap_score(Cg, V)
        near = Cg < 8
        vmax = float(V[near].max()) if near.any() else 0.0
        table[n]["score_cap_predicted"] = sc
        table[n]["vmax_within_8mm_predicted"] = vmax
        if hit:
            table[n]["label"] = "ROD HIT"
            worst["hit"] = max(worst["hit"], (sc, n))
        elif clear:
            worst["clear"] = min(worst["clear"], (sc, n))
        lines.append(f"  {n:38s} {'ROD HIT' if hit else 'clear' if clear else 'unlabelled for rods':20s} score {sc:+.2f}, "
                     f"vmax within 8 mm {vmax:4.0f} mm/s")
    lines.append(f"worst hit score {worst['hit'][0]:+.2f} ({worst['hit'][1]}), worst clear score {worst['clear'][0]:+.2f} "
                 f"({worst['clear'][1]})")
    (ROOT / "experiments/06_rods/results/rod_recalibration.json").write_text(json.dumps({"fits": fits, "runs": table}, indent=1) + "\n")
    (ROOT / "experiments/06_rods/results/rod_recalibration.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
