"""Mac bench: native (parry3d) vs coal through Python. Usage: python experiments/08_native_cost/bench.py"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "experiments", "shared")]
from common import BOUNDS, pose_from_q, to_body_frame  # noqa: E402
from glue import build  # noqa: E402

c, nat = build()
rng = np.random.default_rng(2)
N = 5000


def sets():
    # realistic: the 13 runs' present poses; stress: wide random box (many overlapping)
    import glob
    Ts, ys = [], []
    for f in sorted(glob.glob(os.path.join(HERE, "..", "..", "data", "played_2026-12-16", "*.json"))):
        for d in json.load(open(f)):
            p = d["head_pose"]
            Ts.append(pose_from_q([p[a] for a in ("x", "y", "z", "roll", "pitch", "yaw")]))
            ys.append(d["body_yaw"])
    Q = rng.uniform(BOUNDS[:, 0] * 1.5, BOUNDS[:, 1] * 1.5, (N, 6))
    return {"real frames": (np.array(Ts), np.array(ys)),
            "random wide box": (np.array([pose_from_q(q) for q in Q]), np.zeros(N))}


def pct(a):
    a = np.asarray(a) * 1e6
    return f"p50 {np.percentile(a,50):7.1f}  p99 {np.percentile(a,99):7.1f}  max {a.max():8.1f} us"


out = {}
for name, (Ts, ys) in sets().items():
    n = len(Ts)
    print(f"== {name} (n={n}); {int((np.array([nat.clearance(T, y)[0] for T, y in zip(Ts, ys)])<0).sum())} overlapping")
    t_nat, t_coal, t_nat6 = [], [], []
    for T, y in zip(Ts, ys):
        t = time.perf_counter(); nat.clearance(T, y); t_nat.append(time.perf_counter() - t)
    for T, y in zip(Ts, ys):
        t = time.perf_counter(); c(to_body_frame(T, y)); t_coal.append(time.perf_counter() - t)
    for rep in range(3):
        t = time.perf_counter(); nat.clearance_batch(Ts, ys); tb = (time.perf_counter() - t) / n
    # batch in chunks of 64 poses (what a planner / trajectory check would do)
    chunks = [(Ts[i:i + 64], ys[i:i + 64]) for i in range(0, n - 63, 64)]
    t_chunk = []
    for a, b in chunks:
        t = time.perf_counter(); nat.clearance_batch(a, b); t_chunk.append((time.perf_counter() - t) / len(a))
    print("native single (4x4 numpy in)  ", pct(t_nat))
    print("coal single (via python, incl. frame conv)", pct(t_coal))
    print("native batch, whole set, per pose: %.1f us" % (tb * 1e6))
    print("native batch of 64, per pose  ", pct(t_chunk))
    out[name] = dict(n=n, native_single_us=[float(np.percentile(np.array(t_nat) * 1e6, q)) for q in (50, 99)],
                     coal_single_us=[float(np.percentile(np.array(t_coal) * 1e6, q)) for q in (50, 99)],
                     native_batch_per_pose_us=tb * 1e6,
                     native_batch64_per_pose_us=[float(np.percentile(np.array(t_chunk) * 1e6, q)) for q in (50, 99)])
json.dump(out, open(os.path.join(HERE, "results", "bench_mac.json"), "w"), indent=1)
