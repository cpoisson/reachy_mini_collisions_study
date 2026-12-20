"""Lower-head decomposition: CoACD on the outer head parts (voxel-remeshed to a manifold first, because
head_back/head_mic have non-manifold edges), then every piece lying entirely above the lower 45 mm is
merged into a single upper hull (only the lower head faces the rim). Pieces are in the xl_330 frame.

  python experiments/02_convex_geometry/decompose_head.py --threshold 0.03 --res 120 --out assets/meshes/head_lower"""

import argparse
import os
import time

import coacd
import numpy as np
import trimesh

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from geom import LOWER_HEAD, head_down_axis, real_head_parts

ap = argparse.ArgumentParser()
ap.add_argument("--threshold", type=float, default=0.03)
ap.add_argument("--res", type=int, default=120, help="CoACD manifold preprocess resolution")
ap.add_argument("--out", required=True)
a = ap.parse_args()
M = trimesh.util.concatenate(list(real_head_parts().values()))
up, zlow = head_down_axis()
coacd.set_log_level("warn")
t0 = time.time()
parts = coacd.run_coacd(coacd.Mesh(np.asarray(M.vertices), np.asarray(M.faces)), threshold=a.threshold,
                        preprocess_mode="on", preprocess_resolution=a.res, merge=True, decimate=False, seed=0)
lower, upper = [], []
for v, f in parts:
    h = trimesh.Trimesh(v, f).convex_hull
    (lower if (h.vertices @ up).min() - zlow < LOWER_HEAD / 1e3 else upper).append(h)
if upper:
    lower.append(trimesh.util.concatenate(upper).convex_hull)
os.makedirs(a.out, exist_ok=True)
for f in os.listdir(a.out):
    if f.endswith((".stl", ".obj")):
        os.remove(os.path.join(a.out, f))
for i, h in enumerate(lower):
    assert h.is_watertight and h.is_convex
    h.export(os.path.join(a.out, f"piece_{i:02d}.stl"))
trimesh.util.concatenate(lower).export(os.path.join(a.out, "all_pieces.obj"))
print(f"head: {len(parts)} CoACD parts -> {len(lower)} pieces ({len(upper)} merged into the upper hull), {time.time() - t0:.0f} s")
