"""Mac cost per call, single thread, idle machine (run alone): margin check and full distance.

  OMP_NUM_THREADS=1 python experiments/02_convex_geometry/bench_geo.py"""

import json
import time

import numpy as np

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import pose_from_q
from convex_model import ConvexModel

MODELS = {"coarse 7 blocks / 70-v hull": ("coarse", "coarse"),
          "refined 60 / exact hull": ("assets/meshes/shell_rim_60", "hull"),
          "refined 174 / exact hull": ("assets/meshes/shell_rim_174", "hull")}
tr = np.load("experiments/01_envelopes/results/trajectories.npz")
idx = np.random.default_rng(0).choice(len(tr["q"]), 5000, replace=False)
TL = [pose_from_q(tr["q"][i]) for i in idx]
rep = {}
for name, spec in MODELS.items():
    m = ConvexModel(*spec)
    r = {}
    for kind, fn in (("check_m3", lambda T: m.check(T, 3.0)), ("distance", m.distance)):
        for T in TL[:200]:
            fn(T)
        ts = []
        for T in TL:
            t0 = time.perf_counter_ns()
            fn(T)
            ts.append((time.perf_counter_ns() - t0) / 1e3)
        r[kind] = [float(np.median(ts)), float(np.percentile(ts, 99))]
    rep[name] = r
    print(f"{name:28s} check@3mm {r['check_m3'][0]:6.1f} / {r['check_m3'][1]:6.1f} us   distance {r['distance'][0]:6.1f} / {r['distance'][1]:6.1f} us "
          f"(median / p99); CM4 estimate x11: check ~{r['check_m3'][0] * 11 / 1000:.2f} ms")
json.dump(rep, open("experiments/02_convex_geometry/results/bench_mac.json", "w"), indent=1)
