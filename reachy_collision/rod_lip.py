"""Cheap Stewart-rod test against the rim of the shell opening (filter v2, step 2).

The rods only come near the shell where they cross the rim of the opening: at the back lip (rods 3/4, z about
121-133 mm) and on the sides (rods 2/5, z about 105 mm), see docs/stewart_rods.md and docs/filter_v2.md. The
rim is not flat (crest at z 150 mm at the front, about 133 at the back and 104 on the sides), so instead of
one horizontal plane and a 2D outline, the opening is a table per degree of azimuth: the lip (innermost point
of Pollen's visual shell within ``LIP_BAND_MM`` of the local crest) and the inner wall every mm down to 25 mm
below the crest (the back lip curls inward, and a rod tilted back touches the wall under it).

Per rod (horn-tip ball to head ball, from the daemon's IK of the pose, as in ``reachy_collision.rods``):

1. intersect the rod with the lip height at its own azimuth (one segment-plane intersection, refined once
   with the azimuth of the crossing point);
2. distance from the rod segment to the rim-band points within ``WINDOW_DEG`` of the crossing azimuth;
3. subtract the effective rod radius (calibrated on the labelled runs, ``LipRadii``).

Option (#56, ``RodLip(geometry="spline")``, ``V2Config.rod_lip_geometry``; the table stays the default): a smooth
model of the same band. Per azimuth θ, a profile of 2 segments in the half-plane at θ: from the top of the inner
face (the crest height) to a knee (the near-vertical top of the inner face, which holds the lip), then down the
wall to 25 mm below the crest. Its 5 parameters (top radius, knee depth and radius, bottom radius, crest height)
are periodic cubic B-splines in θ, so the band is a ruled surface. Per rod, the distance is a 1-D minimisation
over θ within the same ±``WINDOW_DEG`` window of exact segment-segment distances. Per azimuth, the profile is the
upper envelope of two lines that both stay inside the mesh's inner face, so the fit lies on the axis side of
the mesh; the B-splines then smooth it, and the largest distance by which a sample of the mesh's inner face lies
on the axis side of the model (``LipModel.fit_error_mm``) is subtracted from every distance. Variant
"spline-local": the error of each azimuth instead (``LipModel.error_mm``, a B-spline upper envelope).

All in the ``body_down_3dprint`` (shell) frame. The full capsule model (``reachy_collision.rod_shell`` and
``experiments/06_rods/rods_scene.py``) stays the reference; ``experiments/05_filter_v2/v2_eval.py`` reports the agreement.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from functools import lru_cache
from typing import NamedTuple

import numpy as np

from .geometry import HEAD_Z_OFFSET, T_BD0, urdf_T
from .kinematics import Kinematics
from .rods import StewartRods, _urdf_path

LIP_BAND_MM = 8.0
WINDOW_DEG = 8
ROWS = 26  # rim band: the lip and the inner wall down to 25 mm below the crest


@lru_cache(maxsize=1)
def shell_triangles() -> np.ndarray:
    """(n, 3, 3) triangles of Pollen's visual shell mesh (body_top_3dprint.stl) [m], shell frame."""
    from ._coal import coal

    root = ET.parse(_urdf_path()).getroot()
    link = next(l for l in root.findall("link") if l.get("name") == "body_down_3dprint")
    for v in link.findall("visual"):
        g = v.find("geometry/mesh")
        if g is not None and g.get("filename").split("/")[-1] == "body_top_3dprint.stl":
            o = v.find("origin")
            T = urdf_T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()])
            path = os.path.join(os.path.dirname(_urdf_path()), "assets", "body_top_3dprint.stl")
            break
    else:  # pragma: no cover
        raise RuntimeError("body_top_3dprint visual not found in the URDF")
    src = coal.MeshLoader().load(path, np.ones(3))
    V = np.array(src.vertices()) @ T[:3, :3].T + T[:3, 3]
    F = np.array([[t[0], t[1], t[2]] for t in (src.tri_indices(i) for i in range(src.num_tris))])
    return V[F]


def shell_section(P: np.ndarray, deg: float):
    """Half-plane section of the triangles P at azimuth deg: segments (m, 2, 3) [m] and their radius along the
    azimuth (m, 2)."""
    th = math.radians(deg)
    n = np.array([-math.sin(th), math.cos(th), 0.0])
    u = np.array([math.cos(th), math.sin(th), 0.0])
    s = P @ n
    cross = np.full((len(P), 3, 3), np.nan)
    for e, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
        m = s[:, a] * s[:, b] < 0
        t = s[m, a] / (s[m, a] - s[m, b])
        cross[m, e] = P[m, a] + t[:, None] * (P[m, b] - P[m, a])
    two = np.sum(~np.isnan(cross[:, :, 0]), axis=1) == 2
    seg = np.array([c[~np.isnan(c[:, 0])] for c in cross[two]])
    rr = seg @ u
    keep = np.all(rr > 0, axis=1)
    return seg[keep], rr[keep]


@lru_cache(maxsize=1)
def lip_table() -> np.ndarray:
    """(360, ROWS, 3) points of the rim band [m], shell frame: per degree of azimuth about the shell axis
    (x = y = 0), the innermost point of Pollen's visual shell at each depth 0, 1, ... ROWS-1 mm below the
    local crest (NaN where the section has no wall at that depth). Row 0 is the lip itself."""
    P = shell_triangles()
    out = np.full((360, ROWS, 3), np.nan)
    for deg in range(360):
        th = math.radians(deg)
        u = np.array([math.cos(th), math.sin(th), 0.0])
        seg, rr = shell_section(P, deg)
        zz = seg[:, :, 2]
        crest = zz.max()
        for k in range(ROWS):
            if k == 0:  # the lip: innermost section point within LIP_BAND_MM of the crest
                band = zz >= crest - LIP_BAND_MM * 1e-3
                i = np.argmin(np.where(band, rr, np.inf))
                out[deg, 0] = seg.reshape(-1, 3)[i]
                continue
            z = crest - k * 1e-3
            m = (np.minimum(zz[:, 0], zz[:, 1]) <= z) & (np.maximum(zz[:, 0], zz[:, 1]) >= z) & (zz[:, 0] != zz[:, 1])
            if m.any():
                f = (z - zz[m, 0]) / (zz[m, 1] - zz[m, 0])
                r = np.min(rr[m, 0] + f * (rr[m, 1] - rr[m, 0]))
                out[deg, k] = np.r_[r * u[:2], z]
    return out


# ------------------------------------------------------------------------------------ smooth model (#56)
ERR_CTRL = 360  # control points of the local fit-error envelope (support 4 deg)
SPLINE_CTRL = 45  # control points of each periodic cubic B-spline in azimuth (one per 8 deg)
FIT_STEP_DEG = 0.1  # mesh cuts of the fit; the fit error is measured on the cuts half-way between them
FIT_DEPTH_MM = 0.1  # samples of the inner face in depth
FIT_ERODE_DEG = 0.2  # each azimuth's profile stays inside the inner face of its neighbours within this
BAND_MM = float(ROWS)  # the model's band reaches 26 mm below its crest, so it covers the table's 25 mm wherever its
# crest spline is within 1 mm of the mesh's crest (fitted and checked to that depth)
KNEE_MM = (0.2, 12.0)  # knee depth range searched
FIT_WEIGHT_MM = 0.5  # weight of a sample: exp(-(its radius - the smallest radius) / this)
REFINE_STEP_DEG = 1.0  # scan of the window, then finer scans around the best azimuth (0.1, then 0.01 deg)
REFINE_LEVELS = 3
SEARCH_TOL_MM = 0.01  # the scans may stop in another basin than the window's minimum: at most 0.006 mm seen
_MODEL_VERSION = 1


def inner_face(P: np.ndarray, degs, depths_mm) -> tuple[np.ndarray, np.ndarray]:
    """Innermost radius [mm] of the shell's sections (len(degs), len(depths)) at each depth below the local
    crest (NaN where the section has no wall there), and the crest height [mm] (len(degs),)."""
    depths = np.asarray(depths_mm, float)
    R = np.full((len(degs), len(depths)), np.nan)
    C = np.zeros(len(degs))
    for i, d in enumerate(degs):
        seg, rr = shell_section(P, d)
        zz = seg[:, :, 2] * 1e3
        rr = rr * 1e3
        C[i] = crest = zz.max()
        z = crest - depths
        lo, hi = np.minimum(zz[:, 0], zz[:, 1]), np.maximum(zz[:, 0], zz[:, 1])
        dz = zz[:, 1] - zz[:, 0]
        m = (lo[None] <= z[:, None]) & (hi[None] >= z[:, None]) & (dz[None] != 0)
        f = (z[:, None] - zz[None, :, 0]) / np.where(dz != 0, dz, 1.0)[None]
        r = np.where(m, rr[None, :, 0] + f * (rr[None, :, 1] - rr[None, :, 0]), np.inf).min(axis=1)
        R[i] = np.where(np.isfinite(r), r, np.nan)
    return R, C


def _lower_hull(x, y):
    h = []
    for i in range(len(x)):
        while len(h) >= 2:
            o, a = h[-2], h[-1]
            if (x[a] - x[o]) * (y[i] - y[o]) - (y[a] - y[o]) * (x[i] - x[o]) <= 0:
                h.pop()
            else:
                break
        h.append(i)
    return np.array(h)


def _support(x, y, h, xbar):
    """(a, b) of the line r = a + b d that supports the lower hull at d = xbar: the line below every point that
    is highest at xbar."""
    k = int(np.clip(np.searchsorted(x[h], xbar, side="right") - 1, 0, len(h) - 2))
    i, j = h[k], h[k + 1]
    b = (y[j] - y[i]) / (x[j] - x[i])
    return y[i] - b * x[i], b


def fit_profile(depths, r) -> tuple[float, float, float, float]:
    """2-segment profile under an inner face r(depth) [mm]: (top radius at depth 0, knee depth, knee radius,
    radius at BAND_MM). The profile is max(line 1, line 2), both lines below every sample (so is the profile);
    line 1 is the highest such line on a weighted average over [0, knee], line 2 over [knee, BAND_MM], and the
    knee minimises the weighted mean gap. The weight exp(-(r - r_min) / FIT_WEIGHT_MM) favours the samples close
    to the innermost one, which the rods reach first: the profile hugs the lip and the near-vertical top of the
    inner face, and the rounding up to the crest, further out, takes the gap."""
    m = np.isfinite(r)
    d, r = depths[m], r[m]
    w = np.exp(-(r - r.min()) / FIT_WEIGHT_MM)
    h = _lower_hull(d, r)
    best = None
    for dk in np.arange(KNEE_MM[0], KNEE_MM[1] + 1e-9, 0.1):
        top, bot = d <= dk, d >= dk
        a1, b1 = _support(d, r, h, np.average(d[top], weights=w[top]))
        a2, b2 = _support(d, r, h, np.average(d[bot], weights=w[bot]))
        gap = np.average(r - np.maximum(a1 + b1 * d, a2 + b2 * d), weights=w)
        if best is None or gap < best[0] - 1e-12:
            best = (gap, a1, b1, a2, b2)
    _, a1, b1, a2, b2 = best
    if abs(b1 - b2) < 1e-9:  # one line: put the knee at the top
        return a1, 1e-3, a1 + 1e-3 * b1, a1 + BAND_MM * b1
    dk = float(np.clip((a2 - a1) / (b1 - b2), 1e-3, BAND_MM - 1e-3))
    return a1, dk, max(a1 + b1 * dk, a2 + b2 * dk), a2 + b2 * BAND_MM


def _pbasis(theta, n):
    """Uniform periodic cubic B-spline over [0, 2 pi) with n control points: (indices (..., 4), weights (..., 4))."""
    u = (np.asarray(theta, float) / (2 * np.pi) * n) % n
    i = np.floor(u).astype(int)
    t = u - i
    t2, t3 = t * t, t * t * t
    w = np.stack([(1 - t) ** 3 / 6, (3 * t3 - 6 * t2 + 4) / 6, (-3 * t3 + 3 * t2 + 3 * t + 1) / 6, t3 / 6], -1)
    idx = (i[..., None] + np.arange(-1, 3)) % n
    return idx, w


def _seg_dist2d(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    t = np.clip(((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy), 0.0, 1.0)
    return np.hypot(px - ax - t * vx, py - ay - t * vy)


@dataclass(frozen=True)
class LipModel:
    """Smooth rim band: per azimuth θ [rad] (shell frame), the profile A (top, crest height), K (knee),
    B (BAND_MM below the crest), from 5 periodic cubic B-splines. Units: mm."""

    coef: np.ndarray  # (5, SPLINE_CTRL): top radius, knee depth, knee radius, bottom radius, crest height
    top_up_mm: float  # A is raised by this above the crest spline, so no sample of the mesh lies above the band
    fit_error_mm: float  # largest distance of a sample of the inner face on the axis side of the model
    stats: dict
    err_coef: np.ndarray | None = None  # (ERR_CTRL,) B-spline upper envelope of that distance per azimuth [mm]

    def error_mm(self, theta):
        """Fit error [mm] to subtract at azimuths theta [rad]: the local envelope, else the global maximum."""
        if self.err_coef is None:
            return np.full(np.shape(theta), self.fit_error_mm)
        idx, w = _pbasis(theta, len(self.err_coef))
        return np.einsum("...k,...k->...", w, self.err_coef[idx])

    def params(self, theta):
        idx, w = _pbasis(theta, self.coef.shape[1])
        return np.einsum("...k,p...k->p...", w, self.coef[:, idx])

    def profile(self, theta):
        """Profile points A, K, B (..., 3) [m] at azimuths theta [rad]."""
        rA, dK, rK, rB, cz = self.params(theta)
        c, s = np.cos(theta), np.sin(theta)
        A = np.stack([rA * c, rA * s, cz + self.top_up_mm], -1) * 1e-3
        K = np.stack([rK * c, rK * s, cz - dK], -1) * 1e-3
        B = np.stack([rB * c, rB * s, cz - BAND_MM], -1) * 1e-3
        return A, K, B

    def knee_z(self, theta):
        _, dK, _, _, cz = self.params(theta)
        return (cz - dK) * 1e-3

    def inward_mm(self, degs, R, C, depths):
        """Per mesh sample (inner face R [mm] at depths below the crest C [mm], azimuths degs): its distance to
        the profile in the half-plane when it lies on the axis side of the model (or above its top), else 0;
        and its signed distance (< 0 on the axis side). Samples below the model's band are left out (NaN)."""
        rA, dK, rK, rB, cz = (v[:, None] for v in self.params(np.radians(degs)))
        zA, zK, zB = cz + self.top_up_mm, cz - dK, cz - BAND_MM
        zr = C[:, None] - np.asarray(depths)[None, :]
        dist = np.minimum(_seg_dist2d(R, zr, rA, zA, rK, zK), _seg_dist2d(R, zr, rK, zK, rB, zB))
        rm = np.where(zr >= zK, rK + (rA - rK) * (zr - zK) / (zA - zK), rB + (rK - rB) * (zr - zB) / (zK - zB))
        inside = (zr > zA) | (R < rm)
        out = zr < zB
        e = np.where(out | np.isnan(R), np.nan, np.where(inside, dist, 0.0))
        signed = np.where(out | np.isnan(R), np.nan, np.where(inside, -dist, dist))
        return e, signed


def fit_lip_model(P: np.ndarray | None = None) -> LipModel:
    """Fit the smooth band to Pollen's visual shell mesh (a few seconds; ``lip_model`` caches it)."""
    P = shell_triangles() if P is None else P
    depths = np.arange(0.0, BAND_MM + 1e-9, FIT_DEPTH_MM)
    degs = np.arange(0.0, 360.0, FIT_STEP_DEG)
    R, C = inner_face(P, degs, depths)
    # inner face of the neighbours within FIT_ERODE_DEG, at the same height, as seen from this azimuth
    w = int(round(FIT_ERODE_DEG / FIT_STEP_DEG))
    prof = np.empty((len(degs), 4))
    for i in range(len(degs)):
        r = R[i].copy()
        for k in range(-w, w + 1):
            if k == 0:
                continue
            j = (i + k) % len(degs)
            dj = depths + (C[j] - C[i])  # this azimuth's depths as depths below the neighbour's crest
            rj = np.interp(dj, depths, np.nan_to_num(R[j], nan=np.inf), left=np.inf, right=np.inf)
            r = np.fmin(r, rj)
        prof[i] = fit_profile(depths, r)
    th = np.radians(degs)
    idx, wt = _pbasis(th, SPLINE_CTRL)
    M = np.zeros((len(th), SPLINE_CTRL))
    np.add.at(M, (np.repeat(np.arange(len(th)), 4), idx.ravel()), wt.ravel())
    Y = np.c_[prof, C]
    coef = np.linalg.lstsq(M, Y, rcond=None)[0].T
    # the error is measured on the cuts half-way between the fitted ones (and on the fitted ones)
    degs_c = degs + FIT_STEP_DEG / 2
    Rc, Cc = inner_face(P, degs_c, depths)
    m0 = LipModel(coef, 0.0, 0.0, {})
    up = max(0.0, float(np.max(np.r_[C - m0.params(th)[4], Cc - m0.params(np.radians(degs_c))[4]])))
    m1 = LipModel(coef, up, 0.0, {})
    e1, s1 = m1.inward_mm(degs, R, C, depths)
    e2, s2 = m1.inward_mm(degs_c, Rc, Cc, depths)
    e, sg = np.r_[e1, e2], np.r_[s1, s2]
    worst = np.unravel_index(np.nanargmax(e), e.shape)
    # local envelope: per azimuth the largest error over the depth, dilated by one fit step; each control point
    # of a uniform cubic B-spline takes the largest value over its support, so the spline is above every sample
    th_all = np.radians(np.r_[degs, degs_c])
    e_az = np.nan_to_num(np.nanmax(np.r_[e1, e2], axis=1), nan=0.0)
    u = (th_all / (2 * np.pi) * ERR_CTRL) % ERR_CTRL
    pad = FIT_STEP_DEG / 360.0 * ERR_CTRL
    err_coef = np.zeros(ERR_CTRL)
    for j in range(ERR_CTRL):  # basis j is non-zero for u in [j - 2, j + 2)
        du = (u - (j - 2)) % ERR_CTRL
        sel = (du < 4 + pad) | (du > ERR_CTRL - pad)
        err_coef[j] = e_az[sel].max() if sel.any() else 0.0
    stats = dict(
        n_ctrl=SPLINE_CTRL, fit_step_deg=FIT_STEP_DEG, depth_step_mm=FIT_DEPTH_MM, erode_deg=FIT_ERODE_DEG,
        samples=int(np.isfinite(e).sum()), top_up_mm=up,
        crest_spline_above_mesh_max_mm=float(np.max(m0.params(th)[4] - C)),
        inward_mm=dict(max=float(np.nanmax(e)), p999=float(np.nanpercentile(e, 99.9)),
                       p99=float(np.nanpercentile(e, 99)),
                       share_inside=float(np.nanmean(e > 0)),
                       at_deg=float(np.r_[degs, degs_c][worst[0]]), at_depth_mm=float(depths[worst[1]])),
        outward_gap_mm=dict(p50=float(np.nanmedian(sg)), p90=float(np.nanpercentile(sg, 90)),
                            p99=float(np.nanpercentile(sg, 99)), max=float(np.nanmax(sg))),
        knee_depth_mm=dict(min=float(prof[:, 1].min()), p50=float(np.median(prof[:, 1])), max=float(prof[:, 1].max())),
    )
    stats["local_error_mm"] = dict(ctrl=ERR_CTRL, p50=float(np.median(err_coef)), p90=float(np.percentile(err_coef, 90)),
                                   max=float(err_coef.max()), share_above_0_05=float(np.mean(err_coef > 0.05)))
    return LipModel(coef, up, float(np.nanmax(e)), stats, err_coef)


@lru_cache(maxsize=1)
def lip_model() -> LipModel:
    """The fitted smooth band, cached on disk (``reachy_collision._cache``) per mesh and fit settings."""
    import hashlib
    import json

    from ._cache import cache_dir

    P = shell_triangles()
    key = hashlib.sha256(np.ascontiguousarray(P).tobytes() + repr(
        (_MODEL_VERSION, SPLINE_CTRL, ERR_CTRL, FIT_STEP_DEG, FIT_DEPTH_MM, FIT_ERODE_DEG, BAND_MM, KNEE_MM, FIT_WEIGHT_MM)).encode()).hexdigest()[:16]
    path = cache_dir() / f"rod_lip_model_{key}.npz"
    if path.exists():
        z = np.load(path)
        return LipModel(z["coef"], float(z["top_up_mm"]), float(z["fit_error_mm"]), json.loads(str(z["stats"])),
                        z["err_coef"])
    m = fit_lip_model(P)
    tmp = path.with_suffix(".tmp.npz")
    np.savez(tmp, coef=m.coef, top_up_mm=m.top_up_mm, fit_error_mm=m.fit_error_mm, stats=json.dumps(m.stats),
             err_coef=m.err_coef)
    os.replace(tmp, path)
    return m


def seg_seg(p1, d1, p2, d2):
    """Closest points of segments p1 + s d1 and p2 + t d2 (s, t in [0, 1]), broadcast over leading axes:
    (distance, point on the first, point on the second). Both segments must have a positive length."""
    r = p1 - p2
    a = np.einsum("...k,...k->...", d1, d1)
    e = np.einsum("...k,...k->...", d2, d2)
    f = np.einsum("...k,...k->...", d2, r)
    c = np.einsum("...k,...k->...", d1, r)
    b = np.einsum("...k,...k->...", d1, d2)
    den = a * e - b * b
    s = np.where(den > 1e-12 * a * e, np.clip((b * f - c * e) / np.where(den > 0, den, 1.0), 0.0, 1.0), 0.0)
    t = (b * s + f) / e
    s = np.where(t < 0, np.clip(-c / a, 0.0, 1.0), np.where(t > 1, np.clip((b - c) / a, 0.0, 1.0), s))
    t = np.clip(t, 0.0, 1.0)
    c1 = p1 + s[..., None] * d1
    c2 = p2 + t[..., None] * d2
    return np.linalg.norm(c1 - c2, axis=-1), c1, c2


@dataclass(frozen=True)
class LipRadii:
    """Effective rod radius [mm] per region of the rim (shell-frame azimuth: 90 deg = front, 270 = back).

    Calibrated on the operator's labels for use on PREDICTED measured poses (tracking model of
    experiments/03_lag_tracking/results/overshoot_model.json), see docs/filter_v2.md: side_to_side_sway (sides) and dance2 (back lip) are
    rod hits at 3.7 and 3.7-4.0 mm centre-line distance, curious1 is a no-hit at 4.7 (sides) and 5.6 (back),
    downcast1 at 6.1 (back). One radius of 4.4 mm separates them in both regions; the nominal shaft radius is
    2.5 mm, the rest is the tracking model's error on the rods.

    First calibration, kept for ``clearance``. After the robot retest of filter v2, the filter uses the
    centre-line distances (``per_rod``) with a speed-dependent criterion instead (filter_v2.ROD_CONTACT_*,
    docs/stewart_rods.md)."""

    back_mm: float = 4.4
    side_mm: float = 4.4
    back_sector_deg: tuple = (225.0, 315.0)

    def at(self, deg: np.ndarray) -> np.ndarray:
        lo, hi = self.back_sector_deg
        return np.where((deg >= lo) & (deg <= hi), self.back_mm, self.side_mm)


class LipContact(NamedTuple):
    signed_mm: float  # min over rods of (centre-line distance to the lip - effective radius)
    rod: int  # 1..6
    azimuth_deg: float
    centre_mm: float  # centre-line distance
    point_rod: np.ndarray  # closest point on the rod, body frame [m]
    normal: np.ndarray  # body frame, from the lip toward the rod


class RodLip:
    def __init__(self, radii: LipRadii | None = None, kinematics: Kinematics | None = None, geometry: str = "table"):
        """``geometry``: "table" (default, the point table), "spline" (the smooth model, #56, its largest fit error
        subtracted everywhere) or "spline-local" (the same with the fit error of each azimuth, a variant)."""
        if geometry not in ("table", "spline", "spline-local"):
            raise ValueError(f"rod lip geometry: {geometry!r}")
        self.geometry = geometry
        self.model = None
        if geometry == "spline-local":
            self.model = lip_model()
        elif geometry == "spline":
            self.model = replace(lip_model(), err_coef=None)
        self.radii = radii or LipRadii()
        self.rods = StewartRods()
        self.kin = kinematics or Kinematics(automatic_body_yaw=False)
        self.band = lip_table()
        self.lip = self.band[:, 0]
        self.lip_z = self.lip[:, 2]
        self._R = T_BD0[:3, :3]
        self._t = T_BD0[:3, 3]

    def joints(self, T_body):
        j = self.kin.ik(T_body, 0.0)
        return j[1:] if np.all(np.isfinite(j)) else None

    def per_rod(self, T_body: np.ndarray, joints6=None):
        """(centre-line distance [mm] (6,), azimuth [deg] (6,), closest rod points (6,3), lip points (6,3)),
        shell frame; None out of IK reach."""
        if joints6 is None:
            joints6 = self.joints(T_body)
            if joints6 is None:
                return None
        low, top, _ = self.rods.ends(T_body, joints6)
        if self.model is not None:
            return self._per_rod_spline(low, top)
        d = top - low
        # 1. crossing with the lip height at the rod's azimuth (refined once)
        mid = 0.5 * (low + top)
        az = np.degrees(np.arctan2(mid[:, 1], mid[:, 0])) % 360
        for _ in range(2):
            zl = self.lip_z[np.round(az).astype(int) % 360]
            t = np.clip((zl - low[:, 2]) / np.where(np.abs(d[:, 2]) > 1e-9, d[:, 2], 1e-9), 0.0, 1.0)
            X = low + t[:, None] * d
            az = np.degrees(np.arctan2(X[:, 1], X[:, 0])) % 360
        # 2. distance from each rod segment to the rim-band points around the crossing azimuth
        k = (np.round(az).astype(int)[:, None] + np.arange(-WINDOW_DEG, WINDOW_DEG + 1)[None, :]) % 360
        E = self.band[k].reshape(6, -1, 3)  # (6, w * ROWS, 3)
        dd = np.einsum("ij,ij->i", d, d)
        tt = np.clip(np.einsum("iwk,ik->iw", E - low[:, None, :], d) / dd[:, None], 0.0, 1.0)
        C = low[:, None, :] + tt[..., None] * d[:, None, :]
        dist = np.linalg.norm(E - C, axis=2)
        dist = np.where(np.isnan(dist), np.inf, dist)
        j = np.argmin(dist, axis=1)
        r = np.arange(6)
        return dist[r, j] * 1e3, np.repeat(k, ROWS, axis=1)[r, j].astype(float), C[r, j], E[r, j]

    def _window_dist(self, low, d, theta):
        """Distance [m] of each rod (low (6,3), direction d (6,3)) to the profile at azimuths theta (6, k) [rad], less
        the fit error there: (distance (6, k), rod points (6, k, 3), profile points (6, k, 3))."""
        A, K, B = self.model.profile(theta)
        p1, d1 = low[:, None, :], d[:, None, :]
        x1, c1, e1 = seg_seg(p1, d1, K, A - K)
        x2, c2, e2 = seg_seg(p1, d1, K, B - K)
        top = x1 <= x2
        D = np.where(top, x1, x2) - self.model.error_mm(theta) * 1e-3  # the fit error, subtracted where it is
        return D, np.where(top[..., None], c1, c2), np.where(top[..., None], e1, e2)

    def _per_rod_spline(self, low, top):
        d = top - low
        # 1. crossing with the knee height at the rod's azimuth (refined twice), as for the table
        mid = 0.5 * (low + top)
        th = np.arctan2(mid[:, 1], mid[:, 0])
        for _ in range(2):
            zl = self.model.knee_z(th)
            t = np.clip((zl - low[:, 2]) / np.where(np.abs(d[:, 2]) > 1e-9, d[:, 2], 1e-9), 0.0, 1.0)
            X = low + t[:, None] * d
            th = np.arctan2(X[:, 1], X[:, 0])
        # 2. minimum over the window: a scan every REFINE_STEP_DEG, then two finer scans (10x each) around the best
        W, h = math.radians(WINDOW_DEG), math.radians(REFINE_STEP_DEG)
        r = np.arange(6)
        lo, hi = th - W, th + W
        grid = th[:, None] + np.arange(-W, W + 1e-12, h)[None, :]
        for level in range(REFINE_LEVELS):
            D, C, E = self._window_dist(low, d, grid)
            j = np.argmin(D, axis=1)
            best = grid[r, j]
            if level == REFINE_LEVELS - 1:
                break
            grid = np.clip(best[:, None] + np.linspace(-h, h, 21)[None, :], lo[:, None], hi[:, None])
            h /= 10
        dist = D[r, j] * 1e3 - SEARCH_TOL_MM
        return dist, np.degrees(best) % 360, C[r, j], E[r, j]

    def clearance(self, T_body: np.ndarray, joints6=None) -> LipContact | None:
        res = self.per_rod(T_body, joints6)
        if res is None:
            return None
        cen, az, C, E = res
        s = cen - self.radii.at(az)
        i = int(np.argmin(s))
        n = C[i] - E[i]
        nn = float(np.linalg.norm(n))
        n = self._R @ (n / nn) if nn > 1e-12 else np.array([0.0, 0.0, 1.0])
        p = self._R @ C[i] + self._t
        p[2] -= HEAD_Z_OFFSET
        return LipContact(float(s[i]), i + 1, float(az[i]), float(cen[i]), p, n)

    def clearance_mm(self, T_body: np.ndarray, joints6=None) -> float:
        c = self.clearance(T_body, joints6)
        return math.inf if c is None else c.signed_mm
