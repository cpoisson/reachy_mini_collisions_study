"""Precompute the 'plane' candidate (and its convex-volume refinement).

* Head: convex hull of the coarse head collision mesh (70 vertices) reduced to N (default 32)
  vertices by farthest-point sampling. The simplification error is the largest distance of a
  dropped vertex outside the reduced hull; candidates subtract it from their clearance so the
  reduced hull stays conservative.
* Shell: (a) a horizontal plane in the body frame, height calibrated later;
  (b) the 7 convex pieces of the coarse shell decomposition as half-space sets (facet planes).
Output: experiments/01_envelopes/results/plane_head32.npz
Usage: python fit_plane.py [--n 32]"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse

import numpy as np
from scipy.spatial import ConvexHull

from common import Clearance

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=32)
a = ap.parse_args()

C = Clearance("mesh")
gh, Th = C.head[0]
V = np.array(gh.points())
V = (Th[:3, :3] @ V.T).T + Th[:3, 3]  # xl_330 frame
H = ConvexHull(V)
V = V[H.vertices]
# farthest point sampling, seeded with the lowest-at-neutral vertex
X0 = C.head_in_body(np.eye(4))
zn = (X0[:3, :3] @ V.T).T[:, 2] + X0[2, 3]
sel = [int(np.argmin(zn))]
d = np.linalg.norm(V - V[sel[0]], axis=1)
while len(sel) < 8:  # small farthest-point seed
    k = int(np.argmax(d))
    sel.append(k)
    d = np.minimum(d, np.linalg.norm(V - V[k], axis=1))
while True:  # greedy: add the vertex furthest outside the current reduced hull
    eq = ConvexHull(V[sel]).equations  # n.x + off <= 0 inside
    out = np.max(V @ eq[:, :3].T + eq[:, 3], axis=1)
    if len(sel) >= min(a.n, len(V)):
        break
    sel.append(int(np.argmax(out)))
R = V[sel]
err = float(max(out.max(), 0.0))
print(f"head hull {len(V)} vertices -> {len(R)}; simplification error (max dropped-vertex distance outside) = {err*1e3:.2f} mm")

pieces = []
for gs, Ts in C.shell:
    P = np.array(gs.points())
    P = (Ts[:3, :3] @ P.T).T + Ts[:3, 3]
    hp = ConvexHull(P)
    pieces.append(hp.equations)
nf = [len(p) for p in pieces]
print(f"shell: {len(pieces)} convex pieces, {sum(nf)} facet half-spaces ({min(nf)}-{max(nf)} per piece)")
L = max(nf)
EQ = np.zeros((len(pieces), L, 4))
EQ[:, :, 3] = -1.0  # padding planes never active (always 'inside by 1 m')
for i, e in enumerate(pieces):
    EQ[i, : len(e)] = e
np.savez(f"{RES}/plane_head{a.n}.npz", R=R, err=err, EQ=EQ, T_bd0_inv=C.T_bd0_inv, T_head_xl=C.T_head_xl)
