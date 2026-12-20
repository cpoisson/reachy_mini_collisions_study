"""Fit of a convex collision model against the visual meshes, measured with rays (what the head/shell sees).

Shell (body frame, +y = robot front): the rim crest is not flat (150 mm front, ~132 back, ~100 sides), so
horizontal rays from the shell axis outward are cast at depths below the local crest (1 mm) for every
azimuth (0.5 deg), plus vertical rays from above onto the crest. gap = r_model - r_real (wall) or
z_real - z_model (crest):
  gap < 0  -> model surface sits inside the head's space (too big, conservative)
  gap > 0  -> model surface is recessed behind the real surface (too small, optimistic)
  a ray that hits the real shell but no piece within +3 mm is a hole/seam; seam width = arc length.
Head: rays from outside toward the head centre, head at the neutral pose, keeping rays whose real hit
lies in the lower 40 mm of the head. gap = t_model - t_real  (> 0 too small / optimistic, < 0 too big).

  python experiments/02_convex_geometry/fit.py [--shell DIR] [--head DIR] [--json out.json]"""

import argparse
import glob
import json
import os

import numpy as np
import trimesh

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import Clearance
from geom import coarse_blocks, coarse_head, real_head_hull, real_head_parts, real_shell_watertight

RIM_DEPTH = 25.0  # rim band = top 25 mm below the local crest


def halfspaces(m):
    n = m.face_normals
    return np.c_[n, -np.einsum("ij,ij->i", n, m.triangles[:, 0])]  # n.x + d <= 0 inside


def ray_convex(O, D, H):
    """entry distance of rays O + tD into convex {n.x + d <= 0}; inf if missed (O outside)."""
    nd = D @ H[:, :3].T  # (R, F)
    no = O @ H[:, :3].T + H[:, 3]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -no / nd
    enter = np.where(nd < 0, t, -np.inf).max(1)
    leave = np.where(nd > 0, t, np.inf).min(1)
    par_out = ((np.abs(nd) < 1e-12) & (no > 0)).any(1)
    hit = (enter <= leave) & (leave >= 0) & ~par_out
    return np.where(hit, np.maximum(enter, 0), np.inf)


def first_hit_model(O, D, pieces):
    return np.min([ray_convex(O, D, halfspaces(p)) for p in pieces], axis=0)


def first_hit_mesh(O, D, mesh, chunk=4000):
    t = np.full(len(O), np.inf)
    for s in range(0, len(O), chunk):
        o, d = O[s:s + chunk], D[s:s + chunk]
        loc, idx, _ = mesh.ray.intersects_location(o, d, multiple_hits=True)
        if len(idx):
            tt = np.einsum("ij,ij->i", loc - o[idx], d[idx])
            np.minimum.at(t, idx + s, tt)
    return t


def load_dir(d):
    return [trimesh.load(f) for f in sorted(glob.glob(os.path.join(d, "piece_*.stl")))]


def az_name(a):
    return ["right", "front-right", "front", "front-left", "left", "back-left", "back", "back-right"][int(((a + 22.5) % 360) // 45)]


def shell_fit(pieces, S):
    """Rim-relative fit. The rim is not flat: its crest is at z 150 mm at the front (body +y, az 90 deg),
    ~132 mm at the back and ~100 mm on the sides, so depths are measured below the local crest."""
    th = np.deg2rad(np.arange(0, 360, 0.5))
    R = np.arange(40.0, 78.0, 0.25)
    TH, RR = np.meshgrid(th, R, indexing="ij")
    O = np.c_[RR.ravel() * np.cos(TH.ravel()), RR.ravel() * np.sin(TH.ravel()), np.full(RR.size, 200.0)] / 1e3
    D = np.tile([0, 0, -1.0], (RR.size, 1))
    zr = (200 - first_hit_mesh(O, D, S) * 1e3).reshape(TH.shape)
    zm = (200 - first_hit_model(O, D, pieces) * 1e3).reshape(TH.shape)
    ztop = zr.max(1)  # local crest height per azimuth (-inf rays give -inf, ignored by max)
    # crest: local model top vs real crest per azimuth (seam azimuths where the model has no top are counted apart)
    ztop_m = zm.max(1)
    crest_seam = ~np.isfinite(ztop_m) | (ztop_m < 66.0)
    gtop_az = np.where(crest_seam, np.nan, ztop - ztop_m)  # > 0: model crest lower than real (optimistic)
    # inner wall: horizontal rays from the axis at depth d below the local crest
    depths = np.arange(0.5, 85.0, 1.0)
    TT, DD = np.meshgrid(th, depths, indexing="ij")
    Z = ztop[:, None] - DD
    ok = Z >= 66.0
    O2 = np.c_[np.zeros(Z.size), np.zeros(Z.size), Z.ravel() / 1e3]
    D2 = np.c_[np.cos(TT.ravel()), np.sin(TT.ravel()), np.zeros(Z.size)]
    tr = (first_hit_mesh(O2, D2, S) * 1e3).reshape(Z.shape)
    tm = (first_hit_model(O2, D2, pieces) * 1e3).reshape(Z.shape)
    tr[~ok] = np.nan
    with np.errstate(invalid="ignore"):
        gap = tm - tr  # >0 recessed (optimistic), <0 intrudes (conservative)
    hole = np.isfinite(tr) & ((tm > tr + 3.0) | ~np.isfinite(tm))  # model recessed > 3 mm or absent
    see_through = np.isfinite(tr) & ~np.isfinite(tm)  # no piece at all along the ray: a true seam
    out = {"by_depth": []}
    for lo, hi in ((0, 5), (5, 10), (10, 15), (15, 25), (25, 40), (40, 85)):
        k = (depths >= lo) & (depths < hi)
        g = gap[:, k]
        g = g[np.isfinite(g)]
        out["by_depth"].append(dict(depth=f"{lo}-{hi}", mean_abs=float(np.mean(np.abs(g))), too_small_max=float(max(g.max(), 0)),
                                    too_big_max=float(max(-g.min(), 0)), p95_abs=float(np.percentile(np.abs(g), 95)),
                                    hole_frac=float(hole[:, k][ok[:, k]].mean())))
    k = depths < 25
    g = gap[:, k]
    gf = g[np.isfinite(g)]
    out["rim_inner_wall"] = dict(mean_abs=float(np.mean(np.abs(gf))), p95_abs=float(np.percentile(np.abs(gf), 95)),
                                 too_small_max=float(max(gf.max(), 0)), too_big_max=float(max(-gf.min(), 0)),
                                 hole_frac=float(hole[:, k].mean()), see_through_frac=float(see_through[:, k].mean()))
    gt = gtop_az[np.isfinite(gtop_az)]
    out["rim_crest"] = dict(mean_abs=float(np.mean(np.abs(gt))), too_low_p50=float(np.median(gt)),
                            too_low_p95=float(np.percentile(gt, 95)), too_low_max=float(max(gt.max(), 0)),
                            too_high_max=float(max(-gt.min(), 0)), frac_az_too_low_over_1mm=float(np.mean(gt > 1)),
                            seam_azimuths_deg=float(crest_seam.sum() * 0.5))
    # worst sectors (by 45 deg)
    sec = {}
    for i, a in enumerate(np.rad2deg(th)):
        n = az_name(a)
        s = sec.setdefault(n, dict(crest_z=0.0, crest_low_max=0.0, wall_small_max=0.0, wall_big_max=0.0))
        s["crest_z"] = max(s["crest_z"], float(ztop[i]))
        s["crest_low_max"] = max(s["crest_low_max"], float(np.nan_to_num(gtop_az[i])))
        gg = gap[i, k][np.isfinite(gap[i, k])]
        if len(gg):
            s["wall_small_max"] = max(s["wall_small_max"], float(gg.max()))
            s["wall_big_max"] = max(s["wall_big_max"], float(-gg.min()))
    out["sectors"] = sec
    # seams: widest contiguous run of see-through rays (no piece at all) at one depth, 3-25 mm below the crest
    widest = (0.0, None)
    for j in np.where((depths >= 3) & (depths < 25))[0]:
        h = see_through[:, j]
        if not h.any():
            continue
        if h.all():
            widest = (float("inf"), dict(depth=float(depths[j])))
            break
        s0 = int(np.argmin(h))
        hr = np.roll(h, -s0)
        j0 = None
        for i in range(len(hr) + 1):
            v = hr[i] if i < len(hr) else False
            if v and j0 is None:
                j0 = i
            elif not v and j0 is not None:
                idx = (np.arange(j0, i) + s0) % len(th)
                w = float(np.nansum(tr[idx, j]) * np.deg2rad(0.5))
                if w > widest[0]:
                    a = float(np.rad2deg(th[idx[len(idx) // 2]]))
                    widest = (w, dict(depth_below_crest=float(depths[j]), az_deg=a, where=az_name(a), z=float(Z[idx[0], j]), r=float(np.nanmean(tr[idx, j]))))
                j0 = None
    out["widest_seam_mm"], out["widest_seam_at"] = widest
    out["_gap"], out["_depths"], out["_th"], out["_ztop"] = gap, depths, th, ztop
    return out


def head_fit(pieces, parts):
    cl = Clearance("mesh")
    X = cl.head_in_body(np.eye(4))  # xl_330 in body frame at neutral
    real = trimesh.util.concatenate(list(parts.values()))
    Vb = real.vertices @ X[:3, :3].T + X[:3, 3]
    zlow = Vb[:, 2].min()
    c = real.vertices.mean(0)
    rng = np.random.default_rng(0)
    d = rng.normal(size=(60000, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    O = c + 0.3 * d
    D = -d
    tr = first_hit_mesh(O, D, real)
    tm = first_hit_model(O, D, pieces)
    P = O + tr[:, None] * D
    zb = P @ X[2, :3] + X[2, 3]
    k = np.isfinite(tr) & ((zb - zlow) * 1e3 < 40)
    g = (tm - tr)[k] * 1e3
    g = g[np.isfinite(g)]
    return dict(rays=int(k.sum()), mean_abs=float(np.mean(np.abs(g))), too_big_max=float(max(-g.min(), 0)),
                too_big_p95=float(np.percentile(-g, 95)), too_small_max=float(max(g.max(), 0)),
                frac_too_big_over_2mm=float(np.mean(-g > 2)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--shell", default=None, help="dir of piece_*.stl (body frame); default: coarse blocks")
    ap.add_argument("--head", default=None, help="dir of piece_*.stl (xl_330 frame), or 'hull' (exact hull of the real head); default: coarse hull")
    ap.add_argument("--json", default=None)
    ap.add_argument("--no-head", action="store_true")
    a = ap.parse_args()
    S = real_shell_watertight()
    sp = load_dir(a.shell) if a.shell else coarse_blocks()
    hp = [real_head_hull()] if a.head == "hull" else load_dir(a.head) if a.head else [coarse_head()]
    sf = shell_fit(sp, S)
    print(f"shell model: {a.shell or 'coarse 7 blocks'} ({len(sp)} pieces)")
    for b in sf["by_depth"]:
        print(f"  {b['depth']:>6s} mm below crest: mean|gap| {b['mean_abs']:5.1f}  p95 {b['p95_abs']:5.1f}  too small max {b['too_small_max']:5.1f}  "
              f"too big max {b['too_big_max']:5.1f}  holes {b['hole_frac']:.1%}")
    for n, s in sf["sectors"].items():
        print(f"  sector {n:11s} crest z {s['crest_z']:5.1f}: crest too low max {s['crest_low_max']:4.1f}, wall (0-25 mm) too small max "
              f"{s['wall_small_max']:4.1f}, too big max {s['wall_big_max']:4.1f}")
    for k in ("rim_inner_wall", "rim_crest"):
        print(f"  {k}: " + ", ".join(f"{n} {v:.2f}" if isinstance(v, float) else f"{n} {v}" for n, v in sf[k].items()))
    print(f"  widest seam in rim band: {sf['widest_seam_mm']:.1f} mm at {sf['widest_seam_at']}")
    hf = {} if a.no_head else head_fit(hp, real_head_parts())
    if hf:
        print(f"head model: {a.head or 'coarse hull'} ({len(hp)} pieces), lower 40 mm: " + ", ".join(f"{n} {v:.2f}" for n, v in hf.items()))
    if a.json:
        json.dump(dict(shell={k: v for k, v in sf.items() if not k.startswith("_")}, head=hf), open(a.json, "w"), indent=1)
        np.savez_compressed(a.json.replace(".json", "_gap.npz"), gap=sf["_gap"], depths=sf["_depths"], th=sf["_th"], ztop=sf["_ztop"])
