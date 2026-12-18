"""Clearance sensitivity per dimension + landscape stats over the sampling box.

Central finite differences of d(q) on random reachable poses near the envelope
(d_simple < 30 mm). Reports median / p90 |dd/dqi| in mm per mm and mm per degree,
and the clearance change produced by sweeping each dim over its range."""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import json
import time

import numpy as np

from common import BOUNDS, DIMS, GroundTruth, pose_from_q

rng = np.random.default_rng(1)
gt = GroundTruth()
N = 20000
qs = rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(N, 6))
t = time.perf_counter()
res = np.array([gt(q) for q in qs])
dt = (time.perf_counter() - t) / N
reach, ds, dm = res[:, 0].astype(bool), res[:, 1], res[:, 2]
print(f"GT eval {dt*1e6:.0f} us/pose (IK + 2 models)")
print(f"in box: reachable {reach.mean():.1%}; reachable&simple<5mm {np.mean(reach & (ds < 0.005)):.1%}; "
      f"reachable&mesh<5mm {np.mean(reach & (dm < 0.005)):.1%}; reachable&simple<=0 {np.mean(reach & (ds <= 0)):.1%}")
print(f"agreement simple vs mesh (5mm) on reachable: {np.mean((ds[reach] < .005) == (dm[reach] < .005)):.1%}; "
      f"corr {np.corrcoef(ds[reach], dm[reach])[0,1]:.3f}")

h = np.array([1e-3, 1e-3, 1e-3, np.deg2rad(1), np.deg2rad(1), np.deg2rad(1)])
sel = np.where(reach & (ds < 0.03))[0][:1500]
out = {}
for model, col in [("simple", 1), ("mesh", 2)]:
    G = []
    for i in sel:
        g = []
        for k in range(6):
            qp, qm = qs[i].copy(), qs[i].copy()
            qp[k] += h[k]
            qm[k] -= h[k]
            f = gt.simple if model == "simple" else gt.mesh
            g.append((f(pose_from_q(qp)) - f(pose_from_q(qm))) / 2 * 1e3)  # mm per (1 mm | 1 deg)
        G.append(g)
    G = np.abs(np.array(G))
    span = (BOUNDS[:, 1] - BOUNDS[:, 0]) / h  # range in mm or deg
    out[model] = {d: dict(med=float(np.median(G[:, k])), p90=float(np.percentile(G[:, k], 90)),
                          swing_mm=float(np.median(G[:, k]) * span[k])) for k, d in enumerate(DIMS)}
    print(f"\n[{model}] |dd/dq| near the envelope (n={len(G)}), units: mm/mm for xyz, mm/deg for rpy")
    for k, d in enumerate(DIMS):
        o = out[model][d]
        print(f"  {d:5s} median {o['med']:.3f}  p90 {o['p90']:.3f}   median*range = {o['swing_mm']:.0f} mm")

json.dump(out, open(f"{RES}/sensitivity.json", "w"), indent=1)
