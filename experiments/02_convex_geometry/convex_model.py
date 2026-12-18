"""Convex-piece clearance model: head pieces (xl_330 frame) vs shell pieces (body_down frame), coal GJK/EPA
(signed: negative = penetration depth), with a bounding-sphere broad-phase.

  m = ConvexModel(shell_dir, head)       # head: "coarse", "hull" (exact hull of the real head) or a pieces dir
  m.distance(T_rel)                     # exact min signed distance [mm]
  m.check(T_rel, margin_mm)             # True if clearance < margin (early exit, prunes far pairs)"""

from __future__ import annotations

import glob
import os

import coal
import numpy as np
import trimesh

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import Clearance
from geom import coarse_blocks, coarse_head, real_head_hull


def to_coal(m: trimesh.Trimesh):
    b = coal.BVHModelOBBRSS()
    b.beginModel(len(m.faces), len(m.vertices))
    b.addVertices(np.asarray(m.vertices, dtype=float))
    b.addTriangles(np.asarray(m.faces, dtype=np.int64))
    b.endModel()
    b.buildConvexHull(True, "Qt")
    return b.convex


def sphere(m):
    c = 0.5 * (m.vertices.min(0) + m.vertices.max(0))
    return c, float(np.linalg.norm(m.vertices - c, axis=1).max())


def load_pieces(spec, kind):
    if spec == "coarse":
        return coarse_blocks() if kind == "shell" else [coarse_head()]
    if spec == "hull":
        return [real_head_hull()]
    return [trimesh.load(f) for f in sorted(glob.glob(os.path.join(spec, "piece_*.stl")))]


class ConvexModel:
    def __init__(self, shell="coarse", head="coarse"):
        self.shell_m, self.head_m = load_pieces(shell, "shell"), load_pieces(head, "head")
        self.shell = [to_coal(m) for m in self.shell_m]
        self.head = [to_coal(m) for m in self.head_m]
        s = [sphere(m) for m in self.shell_m]
        h = [sphere(m) for m in self.head_m]
        self.cs, self.rs = np.array([c for c, _ in s]), np.array([r for _, r in s])
        self.ch, self.rh = np.array([c for c, _ in h]), np.array([r for _, r in h])
        self.I = coal.Transform3s()
        self.req, self.res = coal.DistanceRequest(), coal.DistanceResult()
        self._cl = Clearance("mesh")
        self.n_gjk = 0

    def X(self, T):
        return self._cl.head_in_body(T)

    def _pairs(self, X):
        c = self.ch @ X[:3, :3].T + X[:3, 3]
        lb = np.linalg.norm(c[:, None, :] - self.cs[None], axis=2) - self.rh[:, None] - self.rs[None]  # (H, S) lower bounds
        o = np.argsort(lb, axis=None)
        return lb.ravel()[o], np.unravel_index(o, lb.shape)

    def distance(self, T, with_points=False):
        X = self.X(T)
        t = coal.Transform3s(X[:3, :3], X[:3, 3])
        lb, (hi, si) = self._pairs(X)
        best, pts = np.inf, None
        for k in range(len(lb)):
            if lb[k] >= best:
                break
            self.res.clear()
            self.n_gjk += 1
            d = coal.distance(self.head[hi[k]], t, self.shell[si[k]], self.I, self.req, self.res)
            if d < best:
                best = d
                if with_points:
                    pts = (np.array(self.res.getNearestPoint1()), np.array(self.res.getNearestPoint2()), si[k])
        return (best * 1e3, pts) if with_points else best * 1e3

    def check(self, T, margin_mm):
        """True if clearance < margin. Pairs whose sphere bound already exceeds the margin are skipped."""
        X = self.X(T)
        t = coal.Transform3s(X[:3, :3], X[:3, 3])
        m = margin_mm / 1e3
        lb, (hi, si) = self._pairs(X)
        for k in range(len(lb)):
            if lb[k] >= m:
                return False
            self.res.clear()
            if coal.distance(self.head[hi[k]], t, self.shell[si[k]], self.I, self.req, self.res) < m:
                return True
        return False
