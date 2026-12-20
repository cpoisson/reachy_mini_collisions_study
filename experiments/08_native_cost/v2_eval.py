"""Native filter v2: causal mode (daemon hook, live targets) against full mode (look-ahead), and cost per tick.

For each move: the effective request, the full-mode output and the causal-mode output (one `step` per tick,
the request fed live) go through the same tracking-model prediction (native `predict_move`). Reported:
predicted head slack (>= 0: head_target_mm above the region's contact level), predicted rod criterion
(calibrated contact rule, < 0: predicted rod hit) and the filter's own rod gate (>= 0: rule kept), ticks
modified (> 1 mm or 1 deg against the request), y amplitude ratio and mean velocity correlation (moving axes),
and the cost per tick by tick class, p50 / p99 / max (Mac).

    HF_HUB_OFFLINE=1 python experiments/08_native_cost/v2_eval.py                          # labelled + typical moves
    HF_HUB_OFFLINE=1 python experiments/08_native_cost/v2_eval.py --set max_queries=None   # causal config override
    HF_HUB_OFFLINE=1 python experiments/08_native_cost/v2_eval.py --library                # cost over the whole library
"""
import argparse
import ast
import json
import math
import os
import sys
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path[:0] = [HERE, ROOT, os.path.join(HERE, "..", "..", "experiments", "shared")]

LABELLED = ["helpful1", "lonely1", "fear1", "headbanger_combo", "dance2", "dance3", "side_to_side_sway", "dying1",
            "side_peekaboo", "waiting", "mini-deep-sleep"]
TYPICAL = ["yes1", "no1", "curious1", "cheerful1", "welcoming2", "laughing2", "understanding2", "thoughtful2",
           "simple_nod", "yeah_nod"]


def metrics(nf, cfg, req, out):
    """Prediction and motion metrics of the body-pose sequence `out` against the request `req`."""
    from reachy_collision.filter_v2 import (ROD_CONTACT_CAP_MM, ROD_CONTACT_STATIC_MM, ROD_CONTACT_TAU_S,
                                            ROD_CONTACT_VCAP_MM_S)
    from reachy_collision.frames import xyzrpy_from_pose
    sys.path.insert(0, os.path.join(ROOT, "experiments", "07_trajectory_optimisation"))
    from optimize_trajectory import deviation, expressiveness

    p = nf.predict_move(np.asarray(out, float))
    need = ROD_CONTACT_STATIC_MM + np.minimum(ROD_CONTACT_TAU_S * np.maximum(p["rod_v"] - ROD_CONTACT_VCAP_MM_S, 0),
                                              ROD_CONTACT_CAP_MM)
    rod = np.min(p["rod_c"] - need, axis=1)
    r = {"head_slack": float(np.nanmin(p["head_slack"])), "rod": float(np.nanmin(rod)),
         "rod_gate": float(np.nanmin(p["rod_gate"]))}
    r["contact"] = ("H" if r["head_slack"] < -cfg.head_target_mm + 0.1 else "-") + ("R" if r["rod"] < 0 else "-")
    a = {"axes": np.array([xyzrpy_from_pose(T) for T in req]), "body_yaw": np.zeros(len(req))}
    b = {"axes": np.array([xyzrpy_from_pose(T) for T in out]), "body_yaw": np.zeros(len(out))}
    d, ex = deviation(a, b), expressiveness(a, b)
    moving = [k for k in ex if k != "body_yaw" and ex[k]["range"] > 2.0]
    r.update(modified=int(d["ticks_over_1mm_1deg"]), max_mm=d["max_mm"], max_deg=d["max_deg"],
             y_amp=ex["y"]["amplitude_ratio"] if ex["y"]["range"] > 2.0 else math.nan,
             vel_corr=float(np.mean([ex[k]["vel_corr"] for k in moving])) if moving else 1.0)
    return r


def job(args):
    name, overrides, with_full = args
    from glue import build_v2
    from reachy_collision.filter_v2 import V2Config
    from reachy_collision.moves import load_move

    m = load_move(name)
    cfg = V2Config(rate_hz=1.0 / float(np.median(np.diff(m.t))))
    heads, yaws = np.asarray(m.head, float), [float(x) for x in m.body_yaw]
    res = {"move": name, "n": len(m.t)}
    full = None
    if with_full:
        nf = build_v2(cfg)
        t = time.perf_counter()
        full = nf.run(heads, yaws, m.name)
        res["full_s"] = time.perf_counter() - t
        res["full_cost"] = [(c, float(x)) for c, x in zip(full["cls"], full["cost_s"])]
        res["full_shaping_s"] = full["shaping_s"]
    cf = build_v2(cfg, causal=True, **overrides)
    body, cost, flags = [], [], defaultdict(int)
    for k in range(len(m.t)):
        cf.step(heads[k], yaws[k], float(m.t[k]), m.name)
        L = cf.last
        body.append(L["body_pose"])
        cost.append((L["cls"], L["cost_s"], L["queries"]))
        for f in L["flags"]:
            flags[f] += 1
    res["causal_cost"] = cost
    res["causal_flags"] = dict(flags)
    if full is not None:
        req = full["request_body_pose"]
        res["original"] = metrics(cf, cfg, req, req)
        res["full"] = metrics(cf, cfg, req, full["body_pose"])
        res["causal"] = metrics(cf, cfg, req, body)
    return res


def cost_table(rows, key):
    by = defaultdict(list)
    for r in rows:
        for c in r.get(key, []):
            by[c[0]].append(c[1] * 1e6)
    allc = [x for v in by.values() for x in v]
    lines = []
    for c, v in sorted(by.items(), key=lambda kv: -len(kv[1])) + [("all", allc)]:
        if v:
            lines.append(f"  {c:10s} {len(v):6d} ticks  {np.percentile(v, 50):7.0f} / {np.percentile(v, 99):7.0f} / "
                         f"{max(v):7.0f} us")
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", nargs="*", default=[], help="causal config overrides key=value")
    ap.add_argument("--moves", nargs="*")
    ap.add_argument("--library", action="store_true", help="cost only, every emotion and dance")
    ap.add_argument("--out", default=os.path.join(HERE, "results", "v2_native_eval"))
    ap.add_argument("--jobs", type=int, default=1, help="processes (1 for the cost figures: no contention)")
    args = ap.parse_args()
    ov = {k: ast.literal_eval(v) for k, v in (s.split("=", 1) for s in args.set)}
    if args.library:
        from reachy_collision.moves import dance_names, emotion_names

        names, with_full = emotion_names() + dance_names(), True
    else:
        names, with_full = args.moves or LABELLED + TYPICAL, True
    with ProcessPoolExecutor(args.jobs) as ex:
        rows = list(ex.map(job, [(n, ov, with_full) for n in names]))
    lines = [f"Native filter v2: causal vs full, predicted measured poses (tracking model). Causal overrides: {ov or 'none'}",
             "head: min predicted head slack [mm] (>= 0 keeps head_target_mm above the region's contact level); rod: min",
             "predicted rod criterion [mm] (< 0 predicted hit, calibrated rule); gate: min rod rule of the filter [mm];",
             "contact H/R; modified: ticks > 1 mm or 1 deg; y amp; vel corr. Columns original | full | causal.", ""]
    if not args.library:
        for r in rows:
            o, f, c = r["original"], r["full"], r["causal"]
            lines.append(
                f"{r['move']:18s} contact {o['contact']} {f['contact']} {c['contact']} | head {o['head_slack']:+6.2f} "
                f"{f['head_slack']:+6.2f} {c['head_slack']:+6.2f} | rod {o['rod']:+6.2f} {f['rod']:+6.2f} {c['rod']:+6.2f} | "
                f"gate {f['rod_gate']:+5.2f} {c['rod_gate']:+5.2f} | modified {100 * f['modified'] / r['n']:3.0f}% "
                f"{100 * c['modified'] / r['n']:3.0f}% | max dev {f['max_mm']:4.1f} {c['max_mm']:4.1f} mm | y amp "
                f"{f['y_amp']:.2f} {c['y_amp']:.2f} | vel corr {f['vel_corr']:.2f} {c['vel_corr']:.2f} | flags "
                f"{ {k: v for k, v in r['causal_flags'].items() if k in ('budget', 'deadline', 'latched', 'error')} }")
    lines += ["", "Cost per tick on the Mac, us p50 / p99 / max, by tick class:", "causal (one step per tick, Python call included):"]
    lines += cost_table(rows, "causal_cost")
    lines += ["full (gate per tick; the look-ahead shaping is extra, below):"]
    lines += cost_table(rows, "full_cost")
    sh = [r["full_shaping_s"] / r["n"] * 1e6 for r in rows if "full_shaping_s" in r]
    lines.append(f"  full shaping: {np.median(sh):.0f} us per tick median over moves, max {max(sh):.0f} us "
                 f"(whole move: {sum(r['full_shaping_s'] for r in rows):.1f} s for {len(rows)} moves)")
    q = [c[2] for r in rows for c in r["causal_cost"]]
    lines.append(f"causal GJK queries per tick: p50 {np.percentile(q, 50):.0f}, p99 {np.percentile(q, 99):.0f}, max {max(q)}")
    text = "\n".join(lines)
    print(text)
    suffix = "_library" if args.library else ""
    with open(args.out + suffix + ".txt", "w") as fh:
        fh.write(text + "\n")
    slim = [{k: v for k, v in r.items() if not k.endswith("_cost")} for r in rows]
    with open(args.out + suffix + ".json", "w") as fh:
        json.dump({"overrides": {k: repr(v) for k, v in ov.items()}, "rows": slim}, fh, indent=1, default=float)


if __name__ == "__main__":
    main()
