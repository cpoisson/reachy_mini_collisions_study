"""Seams in the coarse blocks: gaps between adjacent blocks, and whether a measured head pose gets close to
real shell material that no block covers.

  python experiments/02_convex_geometry/seams.py"""

import coal
import numpy as np

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import pose_from_q
from convex_model import ConvexModel, to_coal
from eval_refined import LAB, runs
from fit import az_name, halfspaces
from geom import SHELL_BLOCKS, coarse_blocks

B = coarse_blocks()
C = [to_coal(b) for b in B]
I = coal.Transform3s()
print("min distance between coarse blocks that are < 15 mm apart [mm]:")
for i in range(len(B)):
    for j in range(i + 1, len(B)):
        r = coal.DistanceResult()
        d = coal.distance(C[i], I, C[j], I, coal.DistanceRequest(), r) * 1e3
        if d < 15:
            p = np.array(r.getNearestPoint1()) * 1e3
            print(f"  {SHELL_BLOCKS[i]:8s} - {SHELL_BLOCKS[j]:8s} {d:5.1f}  near z {p[2]:.0f}, {az_name(np.degrees(np.arctan2(p[1], p[0])) % 360)}")
# measured frames: same coarse head hull against the coarse blocks and against the seamless 174-piece rim
mc, mf = ConvexModel("coarse", "coarse"), ConvexModel("assets/meshes/shell_rim_174", "coarse")
Hs = [halfspaces(b) for b in B]
worst = []
for n, Q in runs().items():
    for q in Q:
        T = pose_from_q(q)
        dc = mc.distance(T)
        if dc > 15:
            continue
        df, (p1, p2, _) = mf.distance(T, with_points=True)
        out = min(((p2 @ H[:, :3].T) + H[:, 3]).max() for H in Hs) * 1e3  # >0: real point outside every block
        worst.append((dc - df, n, dc, df, out, p2 * 1e3))
worst.sort(key=lambda w: -w[0])
print("measured frames where the coarse blocks read most optimistic vs the real rim (same coarse head hull):")
for g, n, dc, df, out, p in worst[:6]:
    a = np.degrees(np.arctan2(p[1], p[0])) % 360
    print(f"  {n:14s} {'hit' if LAB[n] else 'no-hit':6s} coarse {dc:5.1f} real-rim {df:5.1f} (coarse optimistic by {g:4.1f}); real contact point "
          f"z {p[2]:.0f} {az_name(a)} is {max(out, 0):.1f} mm outside every block")
n_unc = sum(1 for w in worst if w[4] > 1.0 and w[3] < 5)
print(f"frames with real clearance < 5 mm whose nearest real shell point is > 1 mm outside every block: {n_unc}")
