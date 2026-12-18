"""Shared helpers for ticket A1b (refined rim geometry).

Frames: shell geometry lives in the body_down_3dprint frame ("body frame", z up, rim top at z = 150 mm);
head geometry lives in the xl_330 frame and is placed with Clearance.head_in_body (see ../shared/common.py).
Run from the repository root: python experiments/02_convex_geometry/<script>.py"""

from __future__ import annotations

import os

import numpy as np
import trimesh

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import COARSE, URDF_DIR, _urdf_T

ASSETS = os.path.join(URDF_DIR, "assets")
GEO = os.path.dirname(os.path.abspath(__file__))
T_SHELL = _urdf_T([0, 0, 0.195], [5.72119e-18, 0, -3.14159])  # same origin as the body_top_3dprint visual
T_HEAD = _urdf_T([-0.0535717, -0.0190178, 0.0256147], [1.79194, -1.01151, -1.23139])  # same as head_*_3dprint visuals
SHELL_BLOCKS = ["front_0", "front_1", "front_2", "back_0", "back_1", "back_2", "back_3"]
# head shell parts that form the outside of the head (all share T_HEAD)
HEAD_PARTS = ["head_front_3dprint", "head_back_3dprint", "head_mic_3dprint", "glasses_dolder_3dprint",
              "antenna_holder_l_3dprint", "antenna_holder_r_3dprint", "lens_cap_d30_3dprint", "lens_cap_d40_3dprint"]
RIM_TOP = 0.150
SLEEP_HEAD_POSE = np.array([[0.911, 0.004, 0.413, -0.021], [-0.004, 1.0, -0.001, 0.001],
                            [-0.413, -0.001, 0.911, -0.044], [0.0, 0.0, 0.0, 1.0]])


def load(path, T):
    m = trimesh.load(path, force="mesh")
    m.apply_transform(T)
    return m


def real_shell():
    return load(os.path.join(ASSETS, "body_top_3dprint.stl"), T_SHELL)


def real_shell_watertight():
    """Visual shell made watertight: the 1.15.1 STL has one duplicated face and one sliver triangle
    (three vertices of one non-manifold edge fan at the front rim, z = 148.9 mm); removing them closes it."""
    from collections import Counter

    S = real_shell()
    S.merge_vertices()
    S.update_faces(S.unique_faces())
    S.remove_unreferenced_vertices()
    c = Counter(map(tuple, S.edges_sorted))
    bad = set(v for e, n in c.items() if n != 2 for v in e)
    if bad:
        S.update_faces(~np.array([set(f) <= bad for f in S.faces]))
        S.remove_unreferenced_vertices()
    trimesh.repair.fix_normals(S)
    assert S.is_watertight and S.volume > 0
    return S


def shell_band(z_low):
    """Watertight rim band of the visual shell: everything above z_low [m], capped."""
    B = real_shell_watertight().slice_plane([0, 0, z_low], [0, 0, 1], cap=True)
    B.merge_vertices()
    assert B.is_watertight and B.volume > 0
    return B


def coarse_blocks():
    return [load(os.path.join(COARSE, f"body_top_3dprint_collider_{s}.stl"), T_SHELL) for s in SHELL_BLOCKS]


def real_head_parts():
    return {n: load(os.path.join(ASSETS, f"{n}.stl"), T_HEAD) for n in HEAD_PARTS}


def head_down_axis():
    """Unit vector of body +z (up) in the xl_330 frame at the neutral pose, and the head's lowest height
    along it [m]. 'Lower head' = points less than LOWER_HEAD mm above that lowest point."""
    from common import Clearance

    X = Clearance("mesh").head_in_body(np.eye(4))
    up = X[2, :3]
    v = np.vstack([m.vertices for m in real_head_parts().values()])
    return up, float((v @ up).min())


LOWER_HEAD = 45.0  # mm; a 35 deg tilt lowers a point 55 mm off-axis by ~31 mm


def real_head_hull():
    """Exact convex hull of all outer head parts (never smaller than the real head)."""
    return trimesh.util.concatenate(list(real_head_parts().values())).convex_hull


def coarse_head():
    return load(os.path.join(COARSE, "head_one_3dprint_collider_0.stl"), T_HEAD)
