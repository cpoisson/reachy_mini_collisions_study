"""Runtime candidates (pure Python + numpy, no scipy) for a per-tick head/shell check.

Input everywhere is what the daemon has at IK time: a 4x4 SDK head pose (after
tracking + wobble offsets) and the body yaw. All return a clearance in mm
(>= margin means safe) and can project an unsafe target back toward a safe anchor.
"""

from __future__ import annotations

import math
from array import array

import numpy as np

IDX = {"x": 0, "y": 1, "z": 2, "roll": 3, "pitch": 4, "yaw": 5}


def rel_q(T, body_yaw):
    """(x,y,z [mm], roll,pitch,yaw [deg]) of the head relative to the rotating body.
    Extrinsic xyz euler (= scipy 'xyz' / reachy_mini create_head_pose)."""
    c, s = math.cos(body_yaw), math.sin(body_yaw)
    r00, _r01, _r02 = T[0][0], T[0][1], T[0][2]
    r10, _r11, _r12 = T[1][0], T[1][1], T[1][2]
    r20, r21, r22 = T[2][0], T[2][1], T[2][2]
    # R_rel = Rz(-by) @ R
    a00 = c * r00 + s * r10
    a10 = -s * r00 + c * r10
    a20, a21, a22 = r20, r21, r22
    x = c * T[0][3] + s * T[1][3]
    y = -s * T[0][3] + c * T[1][3]
    pitch = -math.asin(max(-1.0, min(1.0, a20)))
    roll = math.atan2(a21, a22)
    yaw = math.atan2(a10, a00)
    k = 180.0 / math.pi
    return (x * 1e3, y * 1e3, T[2][3] * 1e3, roll * k, pitch * k, yaw * k)


class TableEnvelope:
    """Clearance table over a subset of dims; other dims are box-bounded (outside -> unsafe)."""

    def __init__(self, path, margin_mm=3.0, delta_mm=0.0, mode="linear"):
        t = np.load(path, allow_pickle=True)
        self.dims = [str(d) for d in t["dims"]]
        self.di = [IDX[d] for d in self.dims]
        axes = list(t["axes"])
        self.lo = [float(a[0]) for a in axes]
        self.step = [float(a[1] - a[0]) for a in axes]
        self.n = [len(a) for a in axes]
        D = t["D16"]  # int16, 0.1 mm units (what would ship)
        bounded = eval(str(t["bounded"]))  # noqa: S307 (own file)
        self.box = [(IDX[k], v[0], v[1]) for k, v in bounded.items()]
        self.hi = [lo + st * (n - 1) for lo, st, n in zip(self.lo, self.step, self.n)]
        self.strides = [int(s // D.itemsize) for s in D.strides]
        self.flat = array("h")
        self.flat.frombytes(np.ascontiguousarray(D).tobytes())
        # conservative per-cell minimum of the 2^D corners (nearest-cell mode)
        Cm = D.copy()
        for ax in range(D.ndim):
            sl1 = [slice(None)] * D.ndim
            sl2 = [slice(None)] * D.ndim
            sl1[ax] = slice(0, -1)
            sl2[ax] = slice(1, None)
            Cm = np.minimum(Cm[tuple(sl1)], Cm[tuple(sl2)])
        self.cellmin = array("h")
        self.cellmin.frombytes(np.ascontiguousarray(Cm).tobytes())
        Cm = np.ascontiguousarray(Cm)
        self.cstrides = [int(s // Cm.itemsize) for s in Cm.strides]
        nd = D.ndim
        self.corner_off = [sum(((c >> k) & 1) * self.strides[k] for k in range(nd)) for c in range(1 << nd)]
        self.corner_bits = [[(c >> k) & 1 for k in range(nd)] for c in range(1 << nd)]
        self.margin, self.delta, self.mode = margin_mm, delta_mm, mode
        self.nbytes_int16 = D.size * 2
        self.build_s = float(t["build_s"])

    def clearance_q(self, q):
        for i, lo, hi in self.box:
            if q[i] < lo or q[i] > hi:
                return -1e3
        if self.mode == "cellmin":
            idx = 0
            for k, i in enumerate(self.di):
                u = (q[i] - self.lo[k]) / self.step[k]
                if u < 0 or u > self.n[k] - 1:
                    return -1e3
                j = int(u)
                if j >= self.n[k] - 1:
                    j = self.n[k] - 2
                idx += j * self.cstrides[k]
            return 0.1 * self.cellmin[idx] - self.delta
        base, fr = 0, []
        for k, i in enumerate(self.di):
            u = (q[i] - self.lo[k]) / self.step[k]
            if u < 0 or u > self.n[k] - 1:
                return -1e3
            j = int(u)
            if j >= self.n[k] - 1:
                j = self.n[k] - 2
            fr.append(u - j)
            base += j * self.strides[k]
        acc = 0.0
        flat = self.flat
        for off, bits in zip(self.corner_off, self.corner_bits):
            w = 1.0
            for f, b in zip(fr, bits):
                w *= f if b else 1.0 - f
            acc += w * flat[base + off]
        return 0.1 * acc - self.delta

    def clearance(self, T, body_yaw=0.0):
        return self.clearance_q(rel_q(T, body_yaw))

    def project_q(self, q_target, q_anchor, iters=8):
        """Largest step from a safe anchor toward the target that stays safe (bisection)."""
        if self.clearance_q(q_target) >= self.margin:
            return q_target, 1.0
        lo, hi = 0.0, 1.0
        for _ in range(iters):
            mid = 0.5 * (lo + hi)
            qm = [a + mid * (b - a) for a, b in zip(q_anchor, q_target)]
            if self.clearance_q(qm) >= self.margin:
                lo = mid
            else:
                hi = mid
        return [a + lo * (b - a) for a, b in zip(q_anchor, q_target)], lo

    def gradient_project_q(self, q, iters=4):
        """Alternative: push along the numerical gradient of the table field (1 mm ~ 1 deg metric)."""
        q = list(q)
        for _ in range(iters):
            d = self.clearance_q(q)
            if d >= self.margin:
                break
            g = []
            for k, i in enumerate(self.di):
                h = self.step[k] * 0.5
                qp = list(q)
                qp[i] += h
                qm = list(q)
                qm[i] -= h
                g.append((self.clearance_q(qp) - self.clearance_q(qm)) / (2 * h))
            n2 = sum(v * v for v in g) or 1e-9
            s = (self.margin - d + 0.2) / n2
            for k, i in enumerate(self.di):
                q[i] += s * g[k]
        return q


class CapsuleProxy:
    """Head = capsule (segment + radius) in the xl_330 frame, shell = spheres in body_down frame."""

    def __init__(self, path, margin_mm=3.0, delta_mm=0.0):
        p = np.load(path)
        self.A, self.B, self.rh = p["A"], p["B"], float(p["rh"])
        self.P, self.rs = p["P"], p["rs"]  # (K,3) shell sphere centres [m], radii [m]
        self.T_bd0_inv, self.T_head_xl = p["T_bd0_inv"], p["T_head_xl"]
        self.margin, self.delta = margin_mm, delta_mm
        self.M = self.T_head_xl  # constant
        self.nbytes = self.P.nbytes + self.rs.nbytes

    def clearance(self, T, body_yaw=0.0):
        T = np.asarray(T, dtype=float)
        c, s = math.cos(body_yaw), math.sin(body_yaw)
        Rz = np.array([[c, s, 0, 0], [-s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        Th = Rz @ T
        Th[2, 3] += 0.177
        X = self.T_bd0_inv @ Th @ self.M  # xl_330 in body_down
        R, t = X[:3, :3], X[:3, 3]
        a = R @ self.A + t
        ab = R @ self.B + t - a
        ap = self.P - a
        u = np.clip(ap @ ab / (ab @ ab), 0.0, 1.0)
        d = ap - u[:, None] * ab
        dist = np.sqrt(np.einsum("ij,ij->i", d, d)) - self.rs
        return (dist.min() - self.rh) * 1e3 - self.delta


class HullFilter:
    """Head convex hull reduced to N vertices (experiments/01_envelopes/results/plane_headN.npz, see fit_plane.py) against
    the shell, three variants:
      plane     : lowest hull vertex height above a horizontal plane in the body frame (h_mm)
      halfspace : hull vertices vs the half-spaces of the 7 convex shell pieces
                  (max facet distance per piece = lower bound of the vertex distance; it cannot
                  see a shell edge entering a head face between vertices)
      gjk       : GJK distance (coal) between the reduced hull and the 7 shell pieces
    The hull simplification error is subtracted from the clearance (conservative)."""

    def __init__(self, path, mode="plane", h_mm=0.0, margin_mm=3.0, delta_mm=0.0):
        p = np.load(path)
        self.R, self.err = p["R"], float(p["err"]) * 1e3
        self.EQ = p["EQ"]
        self.n_ = self.EQ[:, :, :3]
        self.off = self.EQ[:, :, 3]
        self.T_bd0_inv, self.M = p["T_bd0_inv"], p["T_head_xl"]
        self.mode, self.h, self.margin, self.delta = mode, h_mm, margin_mm, delta_mm
        if mode == "gjk":
            import coal

            from common import Clearance

            self.coal = coal
            bvh = coal.BVHModelOBBRSS()
            bvh.beginModel(0, len(self.R))
            bvh.addVertices(np.asarray(self.R, dtype=float))
            bvh.endModel()
            bvh.buildConvexHull(True, "Qt")
            self.head = bvh.convex
            self.shell = [(g, coal.Transform3s(T[:3, :3], T[:3, 3])) for g, T in Clearance("mesh").shell]
            self.req, self.res = coal.DistanceRequest(), coal.DistanceResult()

    def _X(self, T, body_yaw):
        T = np.asarray(T, dtype=float)
        c, s = math.cos(body_yaw), math.sin(body_yaw)
        Rz = np.array([[c, s, 0, 0], [-s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        Th = Rz @ T
        Th[2, 3] += 0.177
        return self.T_bd0_inv @ Th @ self.M  # xl_330 in body_down

    def clearance(self, T, body_yaw=0.0):
        X = self._X(T, body_yaw)
        if self.mode == "plane":
            z = self.R @ X[2, :3] + X[2, 3]
            return (z.min() * 1e3 - self.h) - self.err - self.delta
        if self.mode == "halfspace":
            P = self.R @ X[:3, :3].T + X[:3, 3]
            sd = np.einsum("vk,pfk->vpf", P, self.n_) + self.off  # (V, pieces, facets)
            return sd.max(axis=2).min() * 1e3 - self.err - self.delta
        th = self.coal.Transform3s(X[:3, :3], X[:3, 3])
        dmin = np.inf
        for g, ts in self.shell:
            self.res.clear()
            dmin = min(dmin, self.coal.distance(self.head, th, g, ts, self.req, self.res))
        return dmin * 1e3 - self.err - self.delta
