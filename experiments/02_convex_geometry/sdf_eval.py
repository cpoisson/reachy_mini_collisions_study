"""Comparison only: precomputed signed distance field (SDF) of the real shell's rim band, queried at the
head hull's vertices plus edge samples (trilinear interpolation, min over points).

  python experiments/02_convex_geometry/sdf_eval.py --h 1.0 --edge 2.0

Grid: body frame, band bbox + 10 mm, spacing h, truncated at 40 mm, stored as int16 (0.01 mm units).
Distance: KD-tree over 3M surface samples; sign from the 174-piece convex decomposition near the wall.
Limits: a thin wall cannot represent penetrations deeper than about half its thickness (they read as
safe again), and points on the head miss a rim edge that enters a head face between samples.
Accuracy is compared with the 174-piece convex model + the same head hull (GJK) on the library frames."""

import argparse
import json
import time

import numpy as np
import trimesh
from scipy.ndimage import map_coordinates
from scipy.spatial import cKDTree

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import pose_from_q
from convex_model import ConvexModel, load_pieces
from eval_refined import LAB, label_stats, runs
from geom import SLEEP_HEAD_POSE, real_head_hull, shell_band

ap = argparse.ArgumentParser()
ap.add_argument("--h", type=float, default=1.0, help="grid spacing, mm")
ap.add_argument("--edge", type=float, default=2.0, help="edge sample spacing, mm")
ap.add_argument("--z-low", type=float, default=65.0)
ap.add_argument("--json", default="experiments/02_convex_geometry/results/sdf_eval.json")
a = ap.parse_args()

# --------------------------------------------------------------------------- build
t0 = time.time()
B = shell_band(a.z_low / 1e3)
PAD = 10.0  # mm; points outside the grid are at least PAD from the shell
lo, hi = B.bounds[0] * 1e3 - PAD, B.bounds[1] * 1e3 + PAD
axes = [np.arange(lo[i], hi[i] + a.h, a.h) for i in range(3)]
G = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
S, fid = trimesh.sample.sample_surface(B, 3_000_000, seed=0)
S = S * 1e3
d, j = cKDTree(S[::60]).query(G, workers=-1)  # coarse pass (50k samples): fine far from the wall
j = j * 60
near = d < 15.0
dn, jn_ = cKDTree(S).query(G[near], distance_upper_bound=16.0, workers=-1)  # exact pass near the wall
d[near], j[near] = dn, jn_
near = np.isfinite(d) & (j < len(S))
d = np.minimum(d, 40.0)
# sign: inside test against the 174-piece convex decomposition (exact halfspace test, conservative by
# <= 1 mm), only for points within 5 mm of the wall. A nearest-sample normal test flips sign at the
# sharp rim crest, so it is not used.
inside = np.zeros(len(G), bool)
cand = np.where(d < 5.0)[0]
for pc in load_pieces("assets/meshes/shell_rim_174", "shell"):
    lo_p, hi_p = pc.bounds * 1e3
    k = cand[np.all((G[cand] >= lo_p) & (G[cand] <= hi_p), axis=1)]
    if len(k):
        n_ = pc.face_normals
        off = -np.einsum("ij,ij->i", n_, pc.triangles[:, 0]) * 1e3
        inside[k] |= ((G[k] @ n_.T + off) <= 0).all(1)
sdf = np.where(inside, -d, d)
grid = np.round(sdf * 100).astype(np.int16).reshape([len(x) for x in axes])
build_s = time.time() - t0
print(f"SDF grid {grid.shape} at {a.h} mm: {grid.nbytes / 1e6:.1f} MB int16, built in {build_s:.0f} s")

# --------------------------------------------------------------------------- query points (head hull, xl_330 frame)
H = real_head_hull()
pts = [H.vertices]
for e in H.edges_unique:
    p, q = H.vertices[e[0]], H.vertices[e[1]]
    n = int(np.linalg.norm(q - p) * 1e3 // a.edge)
    if n > 0:
        s = np.arange(1, n + 1) / (n + 1)
        pts.append(p + s[:, None] * (q - p))
P = np.vstack(pts)
print(f"query points: {len(H.vertices)} hull vertices + {len(P) - len(H.vertices)} edge samples")
ref = ConvexModel("assets/meshes/shell_rim_174", "hull")
lo_ = lo.astype(float)
hi_ = lo_ + (np.array(grid.shape) - 1) * a.h
g = grid.astype(np.float32) / 100.0


def sdf_clear(T):
    X = ref.X(T)
    W = (P @ X[:3, :3].T + X[:3, 3]) * 1e3
    Wc = np.clip(W, lo_, hi_)
    e = np.linalg.norm(W - Wc, axis=1)  # outside the grid box: at least PAD + e from the shell
    v = map_coordinates(g, ((Wc - lo_) / a.h).T, order=1, mode="nearest")
    return float(np.where(e > 0, PAD + e, v).min())


# --------------------------------------------------------------------------- evaluate
R = runs()
worst = {n: min(sdf_clear(pose_from_q(q)) for q in Q) for n, Q in R.items()}
rep = dict(grid_shape=list(grid.shape), h_mm=a.h, mb_int16=grid.nbytes / 1e6, build_s=build_s, n_points=len(P), worst=worst,
           sleep=sdf_clear(SLEEP_HEAD_POSE))
rep.update(label_stats(worst))
tr = np.load("experiments/01_envelopes/results/trajectories.npz")
ln = [str(x) for x in tr["names"]]
rep["known_safe"] = {"sdk_sleep": rep["sleep"], "waiting": worst["waiting"]}
for e in ("mini-deep-sleep", "toc-toc-toc"):
    rep["known_safe"][e] = min(sdf_clear(pose_from_q(q)) for q in tr["q"][tr["nid"] == ln.index("emo:" + e)])
reach = tr["gt"][:, 0] > 0
TL = [pose_from_q(q) for q in tr["q"]]
ds = np.array([sdf_clear(T) for T in TL])
rep["library_flagged"] = {f"m{mm}": float(np.mean(ds[reach] < mm)) for mm in (0, 3, 5)}
dg = np.array([ref.distance(T) for T in TL])
k = dg < 10
diff = ds[k] - dg[k]
rep["vs_gjk174_near"] = dict(n=int(k.sum()), median=float(np.median(diff)), p99=float(np.percentile(diff, 99)),
                             max_optimistic=float(diff.max()), min=float(diff.min()),
                             frac_sdf_says_safe_gjk_unsafe_m3=float(np.mean((ds >= 3) & (dg < 3))))
idx = np.random.default_rng(0).choice(len(TL), 3000, replace=False)
ts = []
for i in idx:
    t1 = time.perf_counter_ns()
    sdf_clear(TL[i])
    ts.append((time.perf_counter_ns() - t1) / 1e3)
rep["mac_us"] = [float(np.median(ts)), float(np.percentile(ts, 99))]
print("worst measured clearance: " + "  ".join(f"{n} {'H' if LAB[n] else 'n'} {worst[n]:.1f}" for n in LAB))
print(f"correct 0/3/5: {rep['correct_m0']}/{rep['correct_m3']}/{rep['correct_m5']}; sleep {rep['sleep']:.1f}; "
      f"separating margin {rep['separating_margin']}; best single {rep['best_single_margin']}")
print("known-safe: " + ", ".join(f"{kk} {v:.1f}" for kk, v in rep["known_safe"].items()))
print("library flagged: " + " ".join(f"{kk} {v:.1%}" for kk, v in rep["library_flagged"].items()))
print(f"SDF - GJK(174) where GJK < 10 mm: {rep['vs_gjk174_near']}")
print(f"Mac cost {rep['mac_us'][0]:.0f} / {rep['mac_us'][1]:.0f} us (median/p99)")
json.dump(rep, open(a.json, "w"), indent=1)
