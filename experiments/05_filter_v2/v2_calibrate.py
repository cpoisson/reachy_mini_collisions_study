"""Calibration of filter v2 on the operator's labelled before/after session (2026-12-17, 1x).

Labels: docs/operator_session_2026-12-17.md (data/labels_operator_2026-12-17.jsonl). Runs: the live UI logs
of that session (logs/ui, 20:12-20:38, simple page, v1 = pollen-coarse 8 mm), plus the 2026-12-16 recordings
of curious1, downcast1 and proud3 (no-hits, data/played_2026-12-16).

Per run, during playback, on the MEASURED pose and on the pose PREDICTED by the tracking model
(experiments/03_lag_tracking/results/overshoot_model.json) from the logged joint targets:

* head-shell clearance, rim60 + exact head hull;
* rod-shell centre-line distance per rod part (shaft, head socket, horn socket) to the rim60 pieces.

Writes experiments/05_filter_v2/results/v2_calibration.json: the raw per-run minima on the measured and the logged-target-predicted
poses. The values used by filter v2 come from the same pipeline as the filter: the regional head bias from
``experiments/05_filter_v2/v2_eval.py --calibrate`` (predicted minimum per region of the v1 runs that touched), the rod radius
from ``experiments/06_rods/rod_lip_eval.py`` (rim-lip test on the predicted poses of the labelled logs). See
docs/filter_v2.md.

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_calibrate.py
"""

from __future__ import annotations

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

SESSION = ("20261217-2012", "20261217-2038")  # log name range of the labelled session
LABELS = ROOT / "data/labels_operator_2026-12-17.jsonl"
OUT = ROOT / "experiments/05_filter_v2/results/v2_calibration.json"


def session_logs():
    out = []
    for p in sorted(glob.glob(str(ROOT / "logs/ui/*_o[nf]*.jsonl"))):
        name = os.path.basename(p)
        if SESSION[0] <= name[:13] <= SESSION[1] and not name.endswith("_neutral_return.jsonl"):
            out.append(p)
    return out


def labels():
    """move -> {"original": (label, note), "filtered": (label, note)}"""
    out = {}
    for line in LABELS.read_text().splitlines():
        r = json.loads(line)
        parts = ("original", "filtered") if r["part"] == "both" else (r["part"],)
        for p in parts:
            out.setdefault(r["move"], {})[p] = (r["label"], r["note"])
    return out


def _m(x):
    return np.array(x["m"], float).reshape(4, 4)


def live_frames(path):
    """Measured and predicted body-frame poses during playback of one live UI log."""
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from overshoot_model import TrackingModel, load_run

    rows = [json.loads(line) for line in open(path)]
    ticks = [r["scheduled"] for r in rows if r["event"] == "tick"]
    if not ticks:
        return None
    t0, t1 = ticks[0], ticks[-1] + 0.3
    meas = []
    for r in rows:
        if r["event"] == "state" and t0 <= r["received"] <= t1:
            m = r["measured"]
            meas.append(world_to_body(_m(m["head_pose"]), m["body_yaw"]))
    run = load_run(path)
    model = TrackingModel.load()
    kin = Kinematics(automatic_body_yaw=False)
    q = model.predict(run["target"], 0.01, run["measured"][0])
    received = np.array([s["received"] for s in run["states"]])
    t_local = np.interp(run["t"], run["state_t"], received)
    idx = np.clip(np.searchsorted(run["state_t"], run["t"], side="right") - 1, 0, len(run["states"]) - 1)
    pred = []
    for i in np.where((t_local >= t0) & (t_local <= t1))[0][::2]:
        s = run["states"][idx[i]]["measured"]
        seed = world_to_body(_m(s["target_head_pose"]), s["target_body_yaw"])
        F = kin.fk(np.r_[0.0, q[i, 1:]], seed)
        if np.all(np.isfinite(F)):
            pred.append(F)
    return meas, pred


def recorded_frames(name):
    from reachy_collision.frames import pose_from_xyzrpy, world_to_body

    fr = json.load(open(ROOT / f"data/played_2026-12-16/{name}.json"))
    P = lambda p: pose_from_xyzrpy(*[p[k] for k in ("x", "y", "z", "roll", "pitch", "yaw")])  # noqa: E731
    return [world_to_body(P(d["head_pose"]), d["body_yaw"]) for d in fr if d.get("head_pose")], []


def evaluate(job):
    from reachy_collision import Envelope
    from reachy_collision.rod_shell import PARTS, RodShell

    kind, key = job
    frames = live_frames(key) if kind == "live" else recorded_frames(key)
    if frames is None:
        return kind, key, {}
    meas, pred = frames
    env = Envelope("rim60")
    rs = RodShell("rim60")
    out = {}
    for which, frames in (("measured", meas), ("predicted", pred)):
        if not frames:
            continue
        head = [env.clearance_body(T, witness=False) for T in frames]
        parts = {p: [] for p in PARTS}
        best_rod = {p: (np.inf, None, None) for p in PARTS}
        for k, T in enumerate(frames):
            d = rs.parts_mm(T, cutoff_mm=15.0) or {}
            per = {p: np.inf for p in PARTS}
            for (rod, part), (mm, piece, _, _) in d.items():
                if mm < per[part]:
                    per[part] = mm
                if mm < best_rod[part][0]:
                    best_rod[part] = (mm, rod, piece)
            for p in PARTS:
                parts[p].append(per[p])
        out[which] = {"head_min": float(np.min(head)), "frames": len(frames),
                      "parts_min": {p: {"mm": float(best_rod[p][0]), "rod": best_rod[p][1], "piece": best_rod[p][2]}
                                    for p in PARTS}}
    return kind, key, out


def main():
    lab = labels()
    jobs = [("live", p) for p in session_logs()] + [("recorded", n) for n in ("curious1", "downcast1", "proud3")]
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        res = list(ex.map(evaluate, jobs))
    doc = {"labels": lab, "runs": []}
    for kind, key, out in res:
        if kind == "live":
            base = os.path.basename(key)[:-6]
            move, mode = base[16:].rsplit("_", 1)
            part = "filtered" if mode == "on" else "original"
            name = base
        else:
            move, part, name = key, "original", f"2026-12-16 {key}"
        lbl = lab.get(move, {}).get(part, ("no hit (2026-12-16)" if kind == "recorded" else "unlabelled", ""))
        doc["runs"].append({"run": name, "move": move, "part": part, "label": lbl[0], "note": lbl[1], **out})
        m = out.get("measured", {})
        p = out.get("predicted", {})
        pm = m.get("parts_min", {})
        print(f"{name:42s} {part:8s} {lbl[0]:14s} head meas {m.get('head_min', np.nan):6.1f} pred "
              f"{p.get('head_min', np.nan):6.1f} | rods meas shaft {pm.get('shaft', {}).get('mm', np.nan):5.1f} "
              f"head-socket {pm.get('socket_head', {}).get('mm', np.nan):5.1f} horn-socket "
              f"{pm.get('socket_horn', {}).get('mm', np.nan):5.1f} (rod {pm.get('shaft', {}).get('rod')}, "
              f"{pm.get('socket_head', {}).get('rod')}, {pm.get('socket_horn', {}).get('rod')})")
    OUT.write_text(json.dumps(doc) + "\n")
    print(f"wrote {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
