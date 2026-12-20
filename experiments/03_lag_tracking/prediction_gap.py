"""Measured against predicted clearances on the live-UI runs, original and filtered (issue #30).

For every 1x simple-page run of the given moves (logs/ui), during playback, on a 10 ms grid:

* rods: per rod, the rim-lip centre-line distance c on the MEASURED joints (FK, measured motor angles) and on
  the joints PREDICTED from the logged joint targets by the rod lag model (experiments/06_rods/results/overshoot_model_rods.json),
  at the closest measured approach (predicted: the minimum within +-0.1 s), with the measured approach speed
  (largest closing speed over the preceding 100 ms);
* coupled: the same with the coupled tracking model of #42 (experiments/03_lag_tracking/results/tracking_model.json, both channels now);
* head: per shell region (45-degree sectors of the head witness azimuth, body frame), the minimum rim60 + head
  hull clearance on the measured pose and on the poses predicted with the head lag model
  (experiments/03_lag_tracking/results/overshoot_model.json, what the filter's head channel uses) and with the rod lag model.

An unfiltered run that touches is contact-limited: its measured value is the contact level, so its prediction
reads lower. The gap that matters is on the filtered runs (pred - meas > 0: the model is optimistic).

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/03_lag_tracking/prediction_gap.py [move ...]   # -> experiments/03_lag_tracking/results/prediction_gap.{txt,json}
"""

from __future__ import annotations

import glob
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/05_filter_v2"))

MOVES = ("side_to_side_sway", "dance2", "dance3", "side_peekaboo")
SECTORS = ("F", "FL", "L", "BL", "B", "BR", "R", "FR")
MODELS = {"head": "experiments/03_lag_tracking/results/overshoot_model.json", "rods": "experiments/06_rods/results/overshoot_model_rods.json",
          "coupled": "experiments/03_lag_tracking/results/tracking_model.json"}  # #30 head and rod channels; the coupled model of #42
GRID = 0.01


def runs(moves):
    out = []
    for m in moves:
        for p in sorted(glob.glob(str(ROOT / f"logs/ui/*_{m}_*.jsonl"))):
            if not p.endswith(("_on.jsonl", "_off.jsonl", "_v2.jsonl")):
                continue
            rows = [json.loads(line) for line in open(p)]
            if (rows[0].get("page") == "simple" and rows[0].get("speed") == 1.0
                    and sum(r["event"] == "state" for r in rows) > 100 and sum(r["event"] == "tick" for r in rows) > 10):
                out.append(p)
    return out


def job(path):
    from reachy_collision.filter_v2 import FilterV2
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.rod_lip import RodLip
    import overshoot_model as om
    from v2_calibrate import _m

    kin, lip, f = Kinematics(automatic_body_yaw=False), RodLip(), FilterV2()
    rows = [json.loads(line) for line in open(path)]
    ticks = [r["scheduled"] for r in rows if r["event"] == "tick"]
    run = om.load_run(path)
    rec = np.array([s["received"] for s in run["states"]])
    tl = np.interp(run["t"], run["state_t"], rec) - ticks[0]
    idx = np.clip(np.searchsorted(run["state_t"], run["t"], side="right") - 1, 0, len(run["states"]) - 1)
    sel = np.where((tl >= 0) & (tl <= ticks[-1] - ticks[0] + 0.3))[0]
    joints = {"meas": run["measured"]}
    from tracking_model import CoupledModel, clamp

    for k, p in MODELS.items():
        m = CoupledModel.load(ROOT / p) if k == "coupled" else om.TrackingModel.load(ROOT / p)
        joints[k] = m.predict(clamp(run["target"]), GRID, run["measured"][0])
    C = {k: np.full((len(sel), 6), np.nan) for k in joints}
    head = {k: {} for k in joints}
    for key, q in joints.items():
        prev = None
        for n, i in enumerate(sel):
            s = run["states"][idx[i]]["measured"]
            seed = prev if prev is not None else world_to_body(_m(s["target_head_pose"]), s["target_body_yaw"])
            F = kin.fk(np.r_[0.0, q[i, 1:]], seed)
            if not np.all(np.isfinite(F)):
                continue
            prev = F
            r = lip.per_rod(F, q[i, 1:])
            if r is not None:
                C[key][n] = r[0]
            c, w, _ = f.head.contact(F)
            sec = SECTORS[int(((math.degrees(math.atan2(w[1], w[0])) % 360 + 22.5) % 360) // 45)]
            head[key][sec] = min(head[key].get(sec, math.inf), float(c))
    t = tl[sel]
    rods = {}
    for r in range(6):
        cm = C["meas"][:, r]
        if not np.any(np.isfinite(cm)) or np.nanmin(cm) > 8.0:
            continue
        i = int(np.nanargmin(cm))
        win = np.abs(t - t[i]) < 0.1
        v = -np.diff(cm) / GRID  # backward differences on the uniform daemon-time grid, up to the minimum
        back = v[max(0, i - 10):i]  # the intervals of the preceding 100 ms
        rods[r + 1] = {"t": float(t[i]), "measured": float(cm[i]), "predicted": float(np.nanmin(C["rods"][win, r])),
                       "coupled": float(np.nanmin(C["coupled"][win, r])),
                       "speed_measured": float(np.nanmax(back)) if np.any(np.isfinite(back)) else 0.0}
    return os.path.basename(path)[:-6], {"rods": rods, "head": head}


def main():
    paths = runs(sys.argv[1:] or MOVES)
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        res = dict(ex.map(job, paths))
    lines = ["rods: closest measured approach per rod within 8 mm, centre-line c [mm] measured / predicted by the #30 "
             "rod lag model / by the coupled model (+-0.1 s), measured approach speed [mm/s]"]
    for n, d in res.items():
        lines.append(f"  {n:40s} " + "  ".join(f"rod {r}: {x['measured']:.2f} / {x['predicted']:.2f} / "
                                                f"{x['coupled']:.2f} @ {x['speed_measured']:.0f}"
                                                for r, x in d["rods"].items()))
    lines.append("head: min rim60 clearance per region [mm], measured / predicted #30 head lag model / #30 rod lag "
                 "model / coupled model (regions below 8 mm)")
    for n, d in res.items():
        h = d["head"]
        regs = [s for s in SECTORS if min(h["meas"].get(s, 99), h["head"].get(s, 99), h["coupled"].get(s, 99)) < 8]
        lines.append(f"  {n:40s} " + "  ".join(f"{s} {h['meas'].get(s, math.nan):5.1f} / {h['head'].get(s, math.nan):5.1f}"
                                                f" / {h['rods'].get(s, math.nan):5.1f} / {h['coupled'].get(s, math.nan):5.1f}"
                                                for s in regs))
    (ROOT / "experiments/03_lag_tracking/results/prediction_gap.txt").write_text("\n".join(lines) + "\n")
    (ROOT / "experiments/03_lag_tracking/results/prediction_gap.json").write_text(json.dumps(res, indent=1, default=float) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
