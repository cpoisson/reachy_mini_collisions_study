"""Fit the analytic proxy: head capsule + shell point-spheres.

Head: the Placo cylinder itself (simple) or a PCA capsule enclosing the coarse head
mesh (mesh). Shell: the set of shell points that are ever the nearest point to the
head over many random near-contact poses, voxel-downsampled (spheres of radius 0).
Usage: python fit_proxy.py --model simple|mesh [--voxel 4]"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse

import coal
import numpy as np

from common import BOUNDS, Clearance, RustIK, pose_from_q

ap = argparse.ArgumentParser()
ap.add_argument("--model", default="simple")
ap.add_argument("--voxel", type=float, default=4.0)
ap.add_argument("--n", type=int, default=60000)
a = ap.parse_args()

C = Clearance(a.model)
ik = RustIK()
gh, Th = C.head[0]
if a.model == "simple":
    r, hl = gh.radius, gh.halfLength
    A = (Th @ [0, 0, -hl, 1])[:3]
    B = (Th @ [0, 0, hl, 1])[:3]
    rh = r
else:
    V = np.array(gh.points())
    V = (Th[:3, :3] @ V.T).T + Th[:3, 3]  # xl_330 frame
    c = V.mean(0)
    u = np.linalg.svd(V - c)[2][0]
    s = (V - c) @ u
    radial = np.linalg.norm((V - c) - np.outer(s, u), axis=1)
    rh = radial.max()
    # shrink the segment so caps still enclose the extreme vertices
    lo = max(s[i] - np.sqrt(max(rh**2 - radial[i] ** 2, 0)) for i in range(len(s)))
    hi = min(s[i] + np.sqrt(max(rh**2 - radial[i] ** 2, 0)) for i in range(len(s)))
    A, B = c + lo * u, c + hi * u
print(f"head capsule r={rh*1e3:.1f} mm, segment length {np.linalg.norm(B-A)*1e3:.1f} mm")

rng = np.random.default_rng(2)
pts = []
req, res = coal.DistanceRequest(), coal.DistanceResult()
qs = rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(a.n, 6))
for q in qs:
    T = pose_from_q(q)
    X = C.head_in_body(T)
    Tw = X @ Th
    th = coal.Transform3s(Tw[:3, :3], Tw[:3, 3])
    best = (np.inf, None)
    for gs, Ts in C.shell:
        res.clear()
        d = coal.distance(gh, th, gs, coal.Transform3s(Ts[:3, :3], Ts[:3, 3]), req, res)
        if d < best[0]:
            best = (d, np.array(res.getNearestPoint2()))
    if best[0] < 0.03:
        pts.append(best[1])
pts = np.array(pts)
key = np.round(pts / (a.voxel * 1e-3)).astype(int)
_, first = np.unique(key, axis=0, return_index=True)
P = pts[first]
print(f"{len(pts)} near-contact samples -> {len(P)} shell spheres (voxel {a.voxel} mm)")
np.savez(f"{RES}/proxy_{a.model}.npz", A=A, B=B, rh=rh, P=P, rs=np.zeros(len(P)),
         T_bd0_inv=C.T_bd0_inv, T_head_xl=C.T_head_xl)
