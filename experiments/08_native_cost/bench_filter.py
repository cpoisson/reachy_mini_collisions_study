"""Mac bench of the native filter (A3b): cost per tick class over the 13 recorded runs and the whole library.

Usage: HF_HUB_OFFLINE=1 python experiments/08_native_cost/bench_filter.py [--quick]
Writes experiments/08_native_cost/results/bench_filter_mac.json. Costs are measured inside Rust (whole step, IK/FK included) and around the
Python call (adds argument conversion and the GIL round trip).
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "experiments", "shared")]
from glue import build_filter  # noqa: E402
from reachy_collision.filter import CLASSES, FilterConfig  # noqa: E402
from reachy_collision.moves import (LABELS, dance_names, emotion_names, load_dance, load_emotion,  # noqa: E402
                                    load_recorded_run)

ap = argparse.ArgumentParser()
ap.add_argument("--quick", action="store_true")
ap.add_argument("--simplified", default=None, help="npy file of simplified head vertices for rim60")
ap.add_argument("--simplified-error-mm", type=float, default=0.0)
ap.add_argument("--max-queries", default="none", help="comma-separated per-tick budgets to compare, e.g. none,128,256")
a = ap.parse_args()


def trajectories():
    for n in LABELS:
        yield load_recorded_run(n, os.path.join(HERE, "..", "..", "data", "played_2026-12-16"))
    if a.quick:
        return
    for n in emotion_names():
        yield load_emotion(n)
    for n in dance_names():
        yield load_dance(n)


BUDGETS = [None if b == "none" else int(b) for b in a.max_queries.split(",")]
SETUPS = [(g, m, None, 0.0, b) for b in BUDGETS for g, m in (("pollen-coarse", 5.0), ("rim60", 3.0))]
if a.simplified:
    SETUPS += [("rim60", 3.0, np.load(a.simplified), a.simplified_error_mm, b) for b in BUDGETS]


def stats(v):
    v = np.asarray(v) * 1e6
    return dict(n=len(v), p50=float(np.percentile(v, 50)), p99=float(np.percentile(v, 99)), max=float(v.max())) if len(v) else None


out = {}
trs = list(trajectories())
for geo, margin, head, err, budget in SETUPS:
    key = f"{geo} {margin:g} mm" + (f" simplified head (+{err:g} mm)" if head is not None else "") + \
        (f", max_queries {budget}" if budget else "")
    budget_hits, min_slack_safe = 0, np.inf
    inner = {c: [] for c in CLASSES}
    wall = {c: [] for c in CLASSES}
    queries = {c: [] for c in CLASSES}
    for tr in trs:
        dt = np.diff(tr.t)
        f = build_filter(geo, FilterConfig(margin_mm=margin), head_vertices=head, extra_margin_mm=err,
                         rate_hz=1.0 / float(np.median(dt)), max_queries=budget)
        ok = ~tr.missing if tr.missing is not None else np.ones(len(tr), bool)
        k0 = int(np.argmax(ok))
        f.reset(f.reachable_request(tr.head[k0], float(tr.body_yaw[k0]))[0], float(tr.body_yaw[k0]))
        for k in range(len(tr)):
            if not ok[k]:
                continue
            T, by, t = np.ascontiguousarray(tr.head[k]), float(tr.body_yaw[k]), float(tr.t[k])
            t0 = time.perf_counter()
            r = f.step(T, by, t, tr.name)
            w = time.perf_counter() - t0
            last = f.last
            inner[r[2]].append(last["cost_s"])
            wall[r[2]].append(w)
            queries[r[2]].append(last["queries"])
            budget_hits += "budget" in r[4]
    out[key] = {c: dict(rust_us=stats(inner[c]), python_call_us=stats(wall[c]),
                        queries=dict(p50=float(np.percentile(queries[c], 50)), max=int(max(queries[c]))) if queries[c] else None)
                for c in CLASSES}
    out[key]["budget_hits"] = budget_hits
    print(f"== {key}: {sum(len(v) for v in inner.values())} ticks, budget hit on {budget_hits}")
    for c in CLASSES:
        s, q, w = out[key][c]["rust_us"], out[key][c]["queries"], out[key][c]["python_call_us"]
        if s:
            print(f"  {c:12s} n={s['n']:6d}  p50 {s['p50']:7.1f}  p99 {s['p99']:7.1f}  max {s['max']:8.1f} us "
                  f"(python call p99 {w['p99']:7.1f} max {w['max']:8.1f}); queries p50 {q['p50']:.0f} max {q['max']}")
if not a.quick:
    json.dump(out, open(os.path.join(HERE, "results", "bench_filter_mac.json"), "w"), indent=1)
