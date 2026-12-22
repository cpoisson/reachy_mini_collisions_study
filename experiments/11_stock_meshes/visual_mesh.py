"""Each shell shape against Pollen's visual meshes, at the closest frames of 15 moves: does it miss a contact?

"visual" is the distance between points of the visual head and the visual shell; it goes negative when they cross.
The shell is a thin wall, so a negative value means contact, not depth. See README.md for the environment."""

import glob
import os
from dataclasses import replace
from pathlib import Path

import numpy as np
import reachy_mini_safeshell as s
import trimesh
from reachy_mini_safeshell._core.build_geometry import T_SHELL_RPY, T_SHELL_XYZ, _band
from reachy_mini_safeshell._core._cache import reachy_mini_assets
from reachy_mini_safeshell._core.geometry import Piece, get_profile, urdf_T
from scipy.spatial import cKDTree

MOVES = ("helpful1 lonely1 irritated2 dying1 fear1 dance2 enthusiastic2 oops1 relief2 curious1 yes1 downcast1 "
         "mini-deep-sleep waiting toc-toc-toc").split()

rim60 = get_profile("rim60")
fine = [Piece(os.path.basename(f), [f], urdf_T(T_SHELL_XYZ, T_SHELL_RPY))
        for f in sorted(glob.glob(str(reachy_mini_assets() / "collision/fine/body_top*.stl")))]
shapes = {"coarse": get_profile("pollen-coarse").native(),
          "fine": replace(rim60, name="fine", shell=fine, _native=None).native(), "rim60": rim60.native()}
band = _band(0.065)
shell = cKDTree(np.vstack([band.vertices, band.sample(300000, seed=3)]))
parts = [trimesh.load(str(p), force="mesh").apply_transform(h.T) for h in rim60.head for p in h.sources]
points = np.vstack([np.vstack([m.vertices, m.sample(3000, seed=2)]) for m in parts])
points = np.c_[points, np.ones(len(points))]
offset = np.eye(4)
offset[2, 3] = rim60.head_z_offset


def visual_mm(T_body):
    X = (np.linalg.inv(rim60.T_bd0) @ offset @ T_body @ rim60.T_head_xl @ points.T).T[:, :3]
    X = X[X[:, 2] < 0.19]
    d, _ = shell.query(X)
    near = np.flatnonzero(d < 0.03)
    if len(near) > 2500:
        near = np.random.default_rng(0).choice(near, 2500, replace=False)
    inside = band.contains(X[near]) if len(near) else np.zeros(0, bool)
    return -d[near][inside].max() * 1e3 if inside.any() else d.min() * 1e3


def body(move):
    out = []
    for head, yaw in zip(move.head, move.body_yaw):
        R = np.eye(4)
        R[:2, :2] = [[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]]
        out.append(R @ head)
    return np.array(out)


lines = [f"{'move':16} visual" + "".join(f"{n:>9}" for n in shapes) + "   [mm]"]
for name in MOVES:
    T = body(s.load(name))
    c = {n: np.asarray(g.distances_body(T)) for n, g in shapes.items()}
    ks = np.unique(np.r_[c["rim60"].argmin(), c["coarse"].argmin(), np.argsort(c["rim60"])[:60:20]])
    v = [visual_mm(T[k]) for k in ks]
    k = ks[int(np.argmin(v))]
    lines.append(f"{name:16} {min(v):6.1f}" + "".join(f"{c[n][k]:9.1f}" for n in shapes))
text = "\n".join(lines) + "\n"
(Path(__file__).parent / "results/visual_mesh.txt").write_text(text)
print(text)
