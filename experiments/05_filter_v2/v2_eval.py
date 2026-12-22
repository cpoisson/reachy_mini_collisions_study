"""Offline evaluation of filter v2 (docs/filter_v2.md): original targets -> filter -> predicted measured pose.

For every move: the original targets, filter v1 (pollen-coarse 8 mm per tick, native, as on the live UI)
and filter v2 (reachy_collision.filter_v2). Each command sequence goes through the daemon's IK and the
tracking model (``track_model`` of filter_v2_config.json) to the predicted measured pose, whose head clearance (rim60 +
exact head hull) and rod-lip clearance are reported:

* predicted head contact: the head rule violated on the predicted pose, before its margin (head_rule < 0: the
  clearance below the region's static term plus the approach-speed term, experiments/05_filter_v2/head_rule_calibrate.py, #42);
* predicted rod contact: rod-lip clearance < 0 (effective radius 4.4 mm);
* motion: ticks modified (> 1 mm or 1 deg against the original), max deviation, velocity correlation,
  amplitude ratio per body-frame axis (as experiments/07_trajectory_optimisation/optimize_trajectory.py).

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_eval.py --labelled          # the operator's labelled moves
    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_eval.py --library           # all emotions and dances
    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_eval.py --calibrate         # per-region predicted minima of v1
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/07_trajectory_optimisation"))

LABELS = ROOT / "data/labels_operator_2026-12-17.jsonl"
SECTORS = ("F", "FL", "L", "BL", "B", "BR", "R", "FR")
UNCHANGED = ("yes1", "no1", "curious1", "cheerful1", "welcoming2", "laughing2", "understanding2", "thoughtful2",
             "simple_nod", "yeah_nod", "amazed1", "downcast1")
FILTERED_CONTACTS = ("helpful1", "lonely1", "fear1", "headbanger_combo", "dance2", "irritated2")
ROD_HITS = ("side_to_side_sway", "dance2")
ROD_NO_HITS = ("curious1", "downcast1", "proud3")
RETRACT = ("waiting", "mini-deep-sleep", "toc-toc-toc")
# tolerance of the predicted contact test (head rule and rod criterion below 0)
CONTACT_TOL_MM = 0.1


def sector(az):
    return SECTORS[int(((az + 22.5) % 360) // 45)]


def labelled_moves():
    moves = []
    for line in LABELS.read_text().splitlines():
        m = json.loads(line)["move"]
        if m not in moves:
            moves.append(m)
    return moves + [m for m in ("proud3", "relief1", "toc-toc-toc") if m not in moves]


_F = None


def _filter():
    global _F
    if _F is None:
        from reachy_collision.filter_v2 import FilterV2

        _F = FilterV2()
    return _F


def evaluate(name, with_v1=True, keep_series=False):
    from demo.live_core import run_filter
    from reachy_collision.filter_v2 import FilterV2, V2Config, predict_move
    from reachy_collision.frames import world_to_body, xyzrpy_from_pose
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.moves import load_move
    from optimize_trajectory import deviation, expressiveness

    move = load_move(name)
    rate = 1.0 / float(np.median(np.diff(move.t)))
    f = FilterV2(V2Config(rate_hz=rate))
    t0 = time.perf_counter()
    ticks = f.run(move.head, move.body_yaw, move.name)
    v2_s = time.perf_counter() - t0
    kin = Kinematics()
    variants = {"original": [t.request_body_pose for t in ticks], "v2": [t.body_pose for t in ticks]}
    if with_v1:
        poses, yaws, *_ = run_filter(move, "pollen-coarse", 8.0)
        v1 = []
        for P, y in zip(poses, yaws):
            j = kin.ik(np.asarray(P, float), float(y))
            v1.append(world_to_body(np.asarray(P, float), float(j[0]) if np.all(np.isfinite(j)) else float(y)))
        variants["v1"] = v1
    res = {"move": name, "ticks": len(ticks), "allowed": name in f.cfg.allow_tags, "v2_seconds": v2_s,
           "v2_tick_ms": {"mean": 1e3 * float(np.mean([t.cost_s for t in ticks])),
                          "p99": 1e3 * float(np.percentile([t.cost_s for t in ticks], 99)),
                          "max": 1e3 * float(np.max([t.cost_s for t in ticks]))},
           "v2_classes": {c: sum(t.cls == c for t in ticks) for c in sorted({t.cls for t in ticks})}}
    axes = {k: {"axes": np.array([xyzrpy_from_pose(T) for T in v]), "body_yaw": np.zeros(len(v))}
            for k, v in variants.items()}
    for k, v in variants.items():
        p = predict_move(f, v)
        tgt = np.array([f.head.contact(T)[0] for T in v])
        sec = {}
        for c, az in zip(p["head"], p["azimuth"]):
            if np.isfinite(c):
                s = sector(az)
                sec[s] = min(sec.get(s, math.inf), float(c))
        r = {"min_target_head_mm": float(np.min(tgt)), "min_pred_head_mm": float(np.nanmin(p["head"])),
             "min_pred_head_slack_mm": float(np.nanmin(p["head_slack"])), "min_pred_rod_mm": float(np.nanmin(p["rod"])),
             "min_pred_head_rule_mm": float(np.nanmin(p["head_rule"])),
             "pred_head_contact": bool(np.nanmin(p["head_rule"]) < -CONTACT_TOL_MM),
             "pred_rod_contact": bool(np.nanmin(p["rod"]) < 0), "pred_sector_min_mm": sec,
             "fk_failures": int(np.sum([P is None for P in p["poses"]]))}
        if k != "original":
            d = deviation(axes["original"], axes[k])
            ex = expressiveness(axes["original"], axes[k])
            moving = [a for a in ex if a != "body_yaw" and ex[a]["range"] > 2.0]
            r.update({"ticks_modified": int(d["ticks_over_1mm_1deg"]), "max_dev_mm": d["max_mm"], "max_dev_deg": d["max_deg"],
                      "vel_corr_mean": float(np.mean([ex[a]["vel_corr"] for a in moving])) if moving else 1.0,
                      "amplitude_ratio": {a: ex[a]["amplitude_ratio"] for a in ex if a != "body_yaw"},
                      "range_mm_deg": {a: ex[a]["range"] for a in ex if a != "body_yaw"}})
        if keep_series:
            r["series"] = {"pred_head_slack": p["head_slack"].tolist(), "pred_rod": p["rod"].tolist(),
                           "target_head": tgt.tolist()}
        res[k] = r
    if res["allowed"]:
        res["g6"] = g6_metrics(f, ticks, rate)
    return res


def g6_metrics(f, ticks, rate):
    """Retract poses: approach speed below 5 mm, tangential speed in the contact band, and reach."""
    from reachy_collision.frames import pose_delta

    c = np.array([t.target_head_mm for t in ticks])
    req = np.array([t.request_head_mm for t in ticks])
    v_app = [max(0.0, (c[k - 1] - c[k]) * rate) for k in range(1, len(c)) if c[k] < f.cfg.g6_ref_mm]
    dev = [pose_delta(t.body_pose, t.request_body_pose)[0] * 1e3 for t in ticks]
    return {"min_output_mm": float(c.min()), "min_request_mm": float(req.min()),
            "max_approach_mm_s_below_5mm": float(max(v_app)) if v_app else 0.0,
            "final_dev_mm": float(dev[-1]), "max_dev_mm": float(max(dev)),
            "ticks_slowed": int(sum(t.modified for t in ticks))}


def _job(args):
    name, with_v1 = args
    try:
        return evaluate(name, with_v1)
    except Exception as e:  # noqa: BLE001 - reported per move
        return {"move": name, "error": repr(e)}


def run(names, jobs, with_v1=True):
    with ProcessPoolExecutor(jobs) as ex:
        return list(ex.map(_job, [(n, with_v1) for n in names]))


def fmt_row(r):
    if "error" in r:
        return f"{r['move']:22s} ERROR {r['error']}"
    o, v1, v2 = r["original"], r.get("v1", {}), r["v2"]

    def pc(x):
        return ("H" if x.get("pred_head_contact") else "-") + ("R" if x.get("pred_rod_contact") else "-")

    big = v2.get("range_mm_deg", {}).get("y", 0) > 2.0
    amp = v2.get("amplitude_ratio", {}) if big else {}
    amp1 = v1.get("amplitude_ratio", {}) if big else {}
    return (f"{r['move']:22s} pred contact orig/v1/v2 {pc(o)} {pc(v1)} {pc(v2)} | head slack v1 "
            f"{v1.get('min_pred_head_slack_mm', math.nan):6.1f} v2 {v2['min_pred_head_slack_mm']:5.1f} | rod v1 "
            f"{v1.get('min_pred_rod_mm', math.nan):5.1f} v2 {v2['min_pred_rod_mm']:5.1f} | modified v1 "
            f"{100 * v1.get('ticks_modified', 0) / r['ticks']:3.0f}% v2 {100 * v2['ticks_modified'] / r['ticks']:3.0f}% | "
            f"max dev v2 {v2['max_dev_mm']:4.1f} mm {v2['max_dev_deg']:4.1f}° | vel corr v1 {v1.get('vel_corr_mean', math.nan):.2f} "
            f"v2 {v2['vel_corr_mean']:.2f} | y amp v1 {amp1.get('y', math.nan):.2f} v2 {amp.get('y', math.nan):.2f}")


def summarise(out):
    lines = []
    lab = {r["move"]: r for r in out.get("labelled", []) if "error" not in r}
    if lab:
        lines += ["Labelled moves (operator, 2026-12-17): predicted contact (H head, R rod) original / v1 / v2;",
                  "min predicted head slack v1 / v2 [mm, >= 0: the head rule and its margin hold]; min",
                  "predicted rod-lip clearance v1 / v2 [mm]; ticks modified > 1 mm or 1 deg v1 / v2; v2 max deviation;",
                  "velocity correlation v1 / v2; y amplitude ratio v1 / v2 (moves with a y range > 2 mm)", ""]
        groups = (("labelled filtered contacts", FILTERED_CONTACTS), ("rod reference", ("side_to_side_sway",)),
                  ("other risky", ("dance3", "dying1", "side_peekaboo", "scared1")),
                  ("retract (G6)", RETRACT), ("unchanged (no visible change)", UNCHANGED + ("proud3", "relief1")))
        for title, names in groups:
            lines.append(f"-- {title}")
            lines += [fmt_row(lab[n]) for n in names if n in lab]
        for n in RETRACT:
            if n in lab and "g6" in lab[n]:
                g = lab[n]["g6"]
                lines.append(f"   G6 {n}: output min {g['min_output_mm']:.2f} mm (request {g['min_request_mm']:.2f}), max "
                             f"approach speed below 5 mm {g['max_approach_mm_s_below_5mm']:.1f} mm/s, final deviation "
                             f"{g['final_dev_mm']:.2f} mm, max {g['max_dev_mm']:.2f} mm")
        ok = all(lab[n]["v1"]["pred_head_contact"] or lab[n]["v1"]["pred_rod_contact"] for n in FILTERED_CONTACTS)
        clear = all(not (lab[n]["v2"]["pred_head_contact"] or lab[n]["v2"]["pred_rod_contact"]) for n in FILTERED_CONTACTS)
        lines.append(f"\nlabelled filtered contacts predicted as contacts under v1: {ok}; cleared under v2: {clear}")
    lib = [r for r in out.get("library", []) if "error" not in r]
    if lib:
        def count(k, key):
            return sum(r[k][key] for r in lib if k in r)
        n_ticks = sum(r["ticks"] for r in lib)
        lines += ["", f"Library: {len(lib)} moves, {n_ticks} ticks at 50 Hz"]
        for k in ("original", "v1", "v2"):
            lines.append(f"  {k:8s}: moves with a predicted head contact {count(k, 'pred_head_contact')}, rod contact "
                         f"{count(k, 'pred_rod_contact')}")
        for k in ("v1", "v2"):
            mod = sum(r[k]["ticks_modified"] for r in lib)
            safe = [r for r in lib if not (r["original"]["pred_head_contact"] or r["original"]["pred_rod_contact"])
                    and not r["allowed"]]
            mod_safe = sum(r[k]["ticks_modified"] for r in safe) / max(1, sum(r["ticks"] for r in safe))
            untouched = sum(r[k]["ticks_modified"] == 0 for r in safe)
            vc = np.mean([r[k]["vel_corr_mean"] for r in lib if r[k]["ticks_modified"]])
            lines.append(f"  {k}: ticks modified {100 * mod / n_ticks:.1f} %; on the {len(safe)} moves with no predicted "
                         f"contact {100 * mod_safe:.1f} % ({untouched} untouched); mean velocity correlation of the "
                         f"modified moves {vc:.2f}")
        cost = [r["v2_tick_ms"] for r in lib]
        lines.append(f"  v2 cost per tick (Mac, Python): mean {np.mean([c['mean'] for c in cost]):.1f} ms, worst move p99 "
                     f"{max(c['p99'] for c in cost):.0f} ms, max {max(c['max'] for c in cost):.0f} ms")
        worst = sorted(lib, key=lambda r: r["v2"]["min_pred_head_slack_mm"] if not r["allowed"] else 99)[:3]
        lines.append("  lowest v2 predicted head slack outside retract poses: " + ", ".join(
            f"{r['move']} {r['v2']['min_pred_head_slack_mm']:.2f}" for r in worst))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--labelled", action="store_true")
    ap.add_argument("--library", action="store_true")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--moves", nargs="*")
    ap.add_argument("--jobs", type=int, default=min(10, os.cpu_count() or 1))
    args = ap.parse_args()
    out = {}
    if args.moves:
        for r in run(args.moves, args.jobs):
            print(fmt_row(r))
        return
    if args.calibrate or args.labelled:
        rows = run(labelled_moves(), args.jobs)
        out["labelled"] = rows
        for r in rows:
            print(fmt_row(r))
        if args.calibrate:
            print("\npredicted head clearance per region, v1 output (min over the move):")
            for r in rows:
                if "v1" in r:
                    print(f"  {r['move']:22s} " + " ".join(f"{s}:{r['v1']['pred_sector_min_mm'][s]:5.1f}"
                                                         for s in SECTORS if r['v1']['pred_sector_min_mm'].get(s, 99) < 12))
    if args.library:
        from reachy_collision.moves import dance_names, emotion_names

        names = emotion_names() + dance_names()
        rows = run(names, args.jobs)
        out["library"] = rows
        for r in rows:
            print(fmt_row(r))
    if out:
        summary = summarise(out)
        print(summary)
        (ROOT / "experiments/05_filter_v2/results/filter_v2_eval.txt").write_text(summary + "\n")
        key = "library" if args.library and not (args.labelled or args.calibrate) else "labelled" if not args.library else "all"
        path = ROOT / f"experiments/05_filter_v2/results/filter_v2_eval_{key}.json"
        path.write_text(json.dumps(out, indent=1, default=float) + "\n")
        print(f"wrote {path.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
