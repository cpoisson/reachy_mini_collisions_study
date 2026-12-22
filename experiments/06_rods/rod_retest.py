"""Stewart rods on the filter-v2 retest (2026-12-17, 22:40, 1x): measured vs planned rod clearances.

For each run (logs/ui), during playback:

* rods placed from the MEASURED head pose (daemon IK of it) and from the MEASURED joints (horn tips from the
  measured motor angles, head balls from the measured head pose; the closure error says how consistent they
  are);
* rods placed from the PLANNED predicted pose (what filter v2 checked: tracking model on the logged joint
  targets);
* per rod: rim-band centre-line distance (reachy_collision.rod_lip), full mesh centre-line distance (Pollen's
  visual shell, coal), and where on the wall (azimuth, z, depth below the local crest).

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rod_retest.py [log name substrings...]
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
sys.path.insert(0, str(ROOT / "experiments/05_filter_v2"))

DEFAULT = ("224022_dance2_off", "224044_dance2_v2", "224127_side_to_side_sway_off", "224140_side_to_side_sway_v2",
           "203731_side_to_side_sway_off", "201228_dance2_off", "201308_dance2_on",
           "161320_curious1_off", "161833_curious1_off", "202812_downcast1_off", "203556_understanding2_off",
           "203437_cheerful1_off", "203532_laughing2_off", "203324_yes1_off", "203347_no1_off")


def _m(x):
    return np.array(x["m"], float).reshape(4, 4)


def frames(path):
    """[(t, measured body pose, measured joints6, target body pose)] during playback."""
    from reachy_collision.frames import world_to_body

    rows = [json.loads(line) for line in open(path)]
    ticks = [r["scheduled"] for r in rows if r["event"] == "tick"]
    out = []
    for r in rows:
        if r["event"] == "state" and ticks and ticks[0] <= r["received"] <= ticks[-1] + 0.3:
            m = r["measured"]
            out.append((r["received"] - ticks[0], world_to_body(_m(m["head_pose"]), m["body_yaw"]),
                        np.array(m["head_joints"][1:], float),
                        world_to_body(_m(m["target_head_pose"]), m["target_body_yaw"])))
    return out


def job(path):
    import coal

    from reachy_collision.kinematics import Kinematics
    from reachy_collision.rod_lip import RodLip
    from reachy_collision.rods import Capsule
    from rods_scene import Scene
    from v2_calibrate import live_frames

    S, L, kin = Scene(), RodLip(), Kinematics(automatic_body_yaw=False)
    crest = L.band[:, 0, 2]

    def mesh(low, top, i):
        g, tf = S._shape(Capsule("r", i + 1, low[i], top[i], 1e-6))
        S._res.clear()
        d = coal.distance(g, tf, S.shell, S._I, S._req, S._res) * 1e3
        return d, S._res.getNearestPoint2() * 1e3

    def per_pose(T, q):
        low, top, _ = S.rods.ends(T, q)
        cen, az, _, E = L.per_rod(T, q)
        out = []
        for i in range(6):
            d, p = mesh(low, top, i) if cen[i] < 12 else (np.inf, np.full(3, np.nan))
            out.append((cen[i], d, p))
        return out, S.rods.closure_error_mm(T, q)

    res = {"run": os.path.basename(path)[:-6], "series": {}}
    fr = frames(path)
    best = {k: {"lip": (np.inf,), "mesh": (np.inf,)} for k in ("measured_ik", "measured_joints")}
    closure = []
    for t, Tm, qm, _ in fr:
        j = kin.ik(Tm, 0.0)
        if not np.all(np.isfinite(j)):
            continue
        for key, q in (("measured_ik", j[1:]), ("measured_joints", qm)):
            rows, cl = per_pose(Tm, q)
            if key == "measured_joints":
                closure.append(cl)
            for i, (cen, d, p) in enumerate(rows):
                if cen < best[key]["lip"][0]:
                    best[key]["lip"] = (float(cen), i + 1, float(t))
                if d < best[key]["mesh"][0]:
                    az = float(np.degrees(np.arctan2(p[1], p[0])) % 360)
                    depth = float(crest[int(round(az)) % 360] * 1e3 - p[2])
                    best[key]["mesh"] = (float(d), i + 1, float(t), round(az), float(p[2]), depth)
    lf = live_frames(path)
    pred = {"lip": (np.inf,)}
    if lf is not None:
        for P in lf[1]:
            j = kin.ik(P, 0.0)
            if np.all(np.isfinite(j)):
                cen = L.per_rod(P, j[1:])[0]
                i = int(np.argmin(cen))
                if cen[i] < pred["lip"][0]:
                    pred["lip"] = (float(cen[i]), i + 1)
    res.update(best)
    res["predicted_from_targets"] = pred
    res["closure_mm"] = {"median": float(np.median(closure)), "max": float(np.max(closure))} if closure else None
    # joint tracking of the rod motors at the closest measured frame
    return res


def main():
    pats = sys.argv[1:] or DEFAULT
    paths = []
    for p in pats:
        paths += sorted(glob.glob(str(ROOT / f"logs/ui/*{p}*.jsonl")))
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        res = list(ex.map(job, paths))
    for r in res:
        mi, mj = r["measured_ik"], r["measured_joints"]
        print(f"{r['run']:40s} lip centre min: predicted {r['predicted_from_targets']['lip'][0]:5.2f} (rod "
              f"{r['predicted_from_targets']['lip'][1] if len(r['predicted_from_targets']['lip']) > 1 else '-'}), "
              f"measured IK {mi['lip'][0]:5.2f} (rod {mi['lip'][1]} at {mi['lip'][2]:.2f} s), measured joints "
              f"{mj['lip'][0]:5.2f} (rod {mj['lip'][1]}) | mesh: IK {mi['mesh'][0]:5.2f} rod {mi['mesh'][1]} az "
              f"{mi['mesh'][3]} z {mi['mesh'][4]:.0f} depth {mi['mesh'][5]:.0f}; joints {mj['mesh'][0]:5.2f} rod "
              f"{mj['mesh'][1]} az {mj['mesh'][3]} z {mj['mesh'][4]:.0f} | closure {r['closure_mm']['median']:.1f}/"
              f"{r['closure_mm']['max']:.1f} mm")
    (ROOT / "experiments/06_rods/results/rod_retest.json").write_text(json.dumps(res, indent=1, default=float) + "\n")


if __name__ == "__main__":
    main()
