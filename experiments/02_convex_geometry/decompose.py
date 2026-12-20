"""CoACD convex decomposition of the visual shell's rim band (and optionally the lower head).

  python experiments/02_convex_geometry/decompose.py shell --z-low 65 --threshold 0.01 --out assets/meshes/shell_rim_t010
  python experiments/02_convex_geometry/decompose.py head  --threshold 0.02 --out assets/meshes/head_t020

Pieces are written as one STL per piece (body_down frame for the shell, xl_330 frame for the head) plus
a combined OBJ for display. Every piece is re-hulled (scipy Qhull) so it is exactly convex and watertight."""

import argparse
import os
import time

import coacd
import numpy as np
import trimesh

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from geom import shell_band

ap = argparse.ArgumentParser()
ap.add_argument("what", choices=["shell", "head"])
ap.add_argument("--z-low", type=float, default=65.0, help="shell band bottom, mm (body frame)")
ap.add_argument("--threshold", type=float, default=0.01)
ap.add_argument("--resolution", type=int, default=2000)
ap.add_argument("--iters", type=int, default=150)
ap.add_argument("--out", required=True)
a = ap.parse_args()

if a.what == "shell":
    M = shell_band(a.z_low / 1e3)
else:
    from geom import head_lower_solid

    M = head_lower_solid()
coacd.set_log_level("warn")
t0 = time.time()
parts = coacd.run_coacd(coacd.Mesh(np.asarray(M.vertices), np.asarray(M.faces)), threshold=a.threshold,
                        preprocess_mode="off", resolution=a.resolution, mcts_iterations=a.iters,
                        merge=True, decimate=False, max_ch_vertex=256, seed=0)
dt = time.time() - t0
os.makedirs(a.out, exist_ok=True)
for f in os.listdir(a.out):
    if f.endswith((".stl", ".obj")):
        os.remove(os.path.join(a.out, f))
pieces = []
for i, (v, f) in enumerate(parts):
    h = trimesh.Trimesh(v, f).convex_hull
    assert h.is_watertight and h.is_convex
    h.export(os.path.join(a.out, f"piece_{i:02d}.stl"))
    pieces.append(h)
trimesh.util.concatenate(pieces).export(os.path.join(a.out, "all_pieces.obj"))
nv = [len(p.vertices) for p in pieces]
print(f"{a.what}: {len(pieces)} pieces, vertices/piece median {int(np.median(nv))} max {max(nv)}, "
      f"volume ratio pieces/solid {sum(p.volume for p in pieces) / M.volume:.3f}, {dt:.0f} s")
