"""Known-safe rest poses: where do the shell models intrude into the space the head occupies?

mini-deep-sleep (a Pollen emotion in which the head retracts into the shell opening) is taken at its
deepest frame (min z). Volume points of every shell piece are tested against the exact convex hull of the
real head (posed); points that are also > 0.5 mm outside the real visual shell are "phantom" material:
the model fills space where the real shell has nothing. Exports the posed frame for the presentation.

  python experiments/02_convex_geometry/deep_sleep.py"""

import json
import os

import numpy as np
import trimesh

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import pose_from_q
from convex_model import ConvexModel, load_pieces
from fit import az_name
from geom import GEO, real_head_hull, real_head_parts, shell_band

t = np.load("experiments/01_envelopes/results/trajectories.npz")
names = [str(x) for x in t["names"]]
Q = t["q"][t["nid"] == names.index("emo:mini-deep-sleep")]
k = int(np.argmin(Q[:, 2]))
q = Q[k]
T = pose_from_q(q)
X = ConvexModel("coarse", "coarse").X(T)  # xl_330 in body frame
hull = real_head_hull().copy()
hull.apply_transform(X)
Hn = hull.face_normals
Hd = -np.einsum("ij,ij->i", Hn, hull.triangles[:, 0])
band = shell_band(0.065)
rng = np.random.default_rng(0)
ztop = np.load(os.path.join(GEO, "results", "fit_coarse_gap.npz"))
th, zt = ztop["th"], ztop["ztop"]


def intrusion(pieces, label):
    rows = []
    for i, p in enumerate(pieces):
        lo, hi = p.bounds
        P = rng.uniform(lo, hi, size=(200000, 3))
        n_ = p.face_normals
        P = P[((P @ n_.T) - np.einsum("ij,ij->i", n_, p.triangles[:, 0]) <= 0).all(1)]  # inside the piece
        depth = -((P @ Hn.T) + Hd).max(1)  # > 0: inside the head hull, = depth below its surface
        P, depth = P[depth > 0], depth[depth > 0]
        if not len(P):
            continue
        sd = trimesh.proximity.signed_distance(band, P)  # > 0 inside real shell
        ph = sd < -0.5e-3
        if not ph.any():
            continue
        vol = np.prod(hi - lo) * ph.sum() / 200000  # share of the uniform bbox samples
        c = P[ph][np.argmax(depth[ph])]
        a = float(np.degrees(np.arctan2(c[1], c[0])) % 360)
        crest = float(np.interp(np.radians(a), th, zt, period=2 * np.pi))
        rows.append(dict(piece=i, phantom_cm3=float(vol * 1e6), max_depth_in_head_mm=float(depth[ph].max() * 1e3),
                         max_gap_to_real_shell_mm=float(-sd[ph].min() * 1e3), at_z_mm=float(c[2] * 1e3), az_deg=a,
                         where=az_name(a), below_crest_mm=crest - float(c[2] * 1e3)))
    rows.sort(key=lambda r: -r["max_depth_in_head_mm"])
    print(f"{label}: pieces intruding into the head hull with phantom material: {len(rows)}")
    for r in rows[:8]:
        print(f"  piece {r['piece']:3d}: {r['phantom_cm3']:.2f} cm3, up to {r['max_depth_in_head_mm']:.1f} mm inside the head hull, "
              f"up to {r['max_gap_to_real_shell_mm']:.1f} mm away from the real shell, at z {r['at_z_mm']:.0f} "
              f"({r['below_crest_mm']:.0f} mm below the crest), {r['where']} (az {r['az_deg']:.0f})")
    return rows


print(f"mini-deep-sleep deepest frame {k}/{len(Q)}: x {q[0]*1e3:.1f} y {q[1]*1e3:.1f} z {q[2]*1e3:.1f} mm, "
      f"roll {np.degrees(q[3]):.1f} pitch {np.degrees(q[4]):.1f} yaw {np.degrees(q[5]):.1f} deg")
out = dict(frame=k, n_frames=len(Q), q=q.tolist(), T_rel=T.tolist(), T_xl330_in_body=X.tolist())
out["coarse_intrusion"] = intrusion(load_pieces("coarse", "shell"), "coarse 7 blocks")
out["refined60_intrusion"] = intrusion(load_pieces("assets/meshes/shell_rim_60", "shell"), "refined 60 pieces")
for nm, (s, h) in {"coarse": ("coarse", "coarse"), "refined_60_hull": ("assets/meshes/shell_rim_60", "hull")}.items():
    out[f"clearance_{nm}_mm"] = ConvexModel(s, h).distance(T)
print(f"clearance at this frame: coarse {out['clearance_coarse_mm']:.1f} mm, refined {out['clearance_refined_60_hull_mm']:.1f} mm")
# real visual meshes at this frame: deepest head vertex inside the real shell (per part)
real = {}
for n, m in real_head_parts().items():
    V = m.vertices @ X[:3, :3].T + X[:3, 3]
    real[n] = float(trimesh.proximity.signed_distance(band, V).max() * 1e3)
out["real_mesh_max_vertex_depth_inside_shell_mm"] = real
print("real visual meshes, deepest head vertex inside the shell [mm] (negative = clear): "
      + ", ".join(f"{n.replace('_3dprint', '')} {v:.2f}" for n, v in sorted(real.items(), key=lambda x: -x[1])[:3]))
# export for the presentation (body_down frame, metres)
d = "assets/meshes/deep_sleep"  # Pollen-derived meshes
os.makedirs(d, exist_ok=True)
head = trimesh.util.concatenate(list(real_head_parts().values()))
head.apply_transform(X)
head.export(os.path.join(d, "mini_deep_sleep_deepest_head_visual.stl"))
hull.export(os.path.join(d, "mini_deep_sleep_deepest_head_hull.obj"))
json.dump(out, open(os.path.join(d, "mini_deep_sleep_deepest.json"), "w"), indent=1)
