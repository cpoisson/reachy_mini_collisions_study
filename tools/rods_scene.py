"""Exact-mesh scene for the Stewart rod study (docs/stewart_rods.md).

Pollen's visual meshes (reachy_mini 1.15.1 robot.urdf) as coal BVH models:
* ``shell``: body_top_3dprint (the outer shell), body_down_3dprint frame;
* ``fixed``: every other visual of body_down_3dprint (plates, tricap, speaker, motor cases, bolts);
* ``head``: every visual of xl_330 (head shell parts, platform, camera, antenna holders), xl_330 frame.
Capsules come from reachy_collision.rods. Distances are capsule-to-triangle-mesh distances in mm
(0 or below = touching).
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET

import numpy as np

import coal
from reachy_collision.geometry import T_HEAD_XL, urdf_T
from reachy_collision.rods import Capsule, StewartRods, _urdf_path

HEAD_END_EXCLUDE = 0.012  # rod shaft within 12 mm of its head ball is part of the legitimate joint


def _visuals(link):
    out = []
    for v in link.findall("visual"):
        g = v.find("geometry/mesh")
        if g is None:
            continue
        o = v.find("origin")
        T = urdf_T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()])
        out.append((g.get("filename").split("/")[-1][:-4], T))
    return out


def _bvh(paths_T):
    m = coal.BVHModelOBBRSS()
    m.beginModel(0, 0)
    loader = coal.MeshLoader()
    for p, T in paths_T:
        src = loader.load(p, np.ones(3))
        V = np.array(src.vertices()) @ T[:3, :3].T + T[:3, 3]
        base = m.num_vertices
        tris = [src.tri_indices(i) for i in range(src.num_tris)]
        m.addVertices(np.asarray(V, dtype=float))
        idx = np.array([[t[0], t[1], t[2]] for t in tris], dtype=np.int64) + base
        m.addTriangles(idx)
    m.endModel()
    return m


class Scene:
    def __init__(self):
        r = ET.parse(_urdf_path()).getroot()
        L = {l.get("name"): l for l in r.findall("link")}
        A = os.path.join(os.path.dirname(_urdf_path()), "assets")
        bd = _visuals(L["body_down_3dprint"])
        self.shell = _bvh([(f"{A}/{n}.stl", T) for n, T in bd if n == "body_top_3dprint"])
        self.fixed = _bvh([(f"{A}/{n}.stl", T) for n, T in bd if n != "body_top_3dprint"])
        self.head = _bvh([(f"{A}/{n}.stl", T) for n, T in _visuals(L["xl_330"])])
        self.rods = StewartRods()
        self._req = coal.DistanceRequest()
        self._res = coal.DistanceResult()
        self._I = coal.Transform3s()

    @staticmethod
    def _shape(c: Capsule):
        d = c.b - c.a
        L = float(np.linalg.norm(d))
        if L < 1e-9:
            return coal.Sphere(c.r), coal.Transform3s(np.eye(3), np.asarray(c.a, float))
        z = d / L
        x = np.cross(z, [1.0, 0, 0] if abs(z[0]) < 0.9 else [0, 1.0, 0])
        x /= np.linalg.norm(x)
        R = np.column_stack([x, np.cross(z, x), z])
        return coal.Capsule(c.r, L), coal.Transform3s(R, np.asarray(0.5 * (c.a + c.b), float))

    def dist_mm(self, c: Capsule, bvh, T_bvh=None) -> float:
        g, tf = self._shape(c)
        tb = self._I if T_bvh is None else coal.Transform3s(T_bvh[:3, :3], T_bvh[:3, 3])
        self._res.clear()
        return coal.distance(g, tf, bvh, tb, self._req, self._res) * 1e3

    # ------------------------------------------------------------------ horns (exact meshes)
    def _horn_setup(self):
        r = ET.parse(_urdf_path()).getroot()
        L = {l.get("name"): l for l in r.findall("link")}
        A = os.path.join(os.path.dirname(_urdf_path()), "assets")
        self.horn = _bvh([(f"{A}/{n}.stl", T) for n, T in _visuals(L["dc15_a01_horn_dummy"])
                         if n != "dc15_a01_horn_dummy"])  # arm + ball; the hub disc only turns in place
        # fixed parts other than each horn's own motor (parts placed within 12 mm of its joint origin)
        bd = [(n, T) for n, T in _visuals(L["body_down_3dprint"]) if n != "body_top_3dprint"]
        self.fixed_not_own = []
        for Tm in self.rods.geo.T_motor:
            keep = [(f"{A}/{n}.stl", T) for n, T in bd if np.linalg.norm(T[:3, 3] - Tm[:3, 3]) >= 0.012]
            self.fixed_not_own.append(_bvh(keep))
        hv = np.array(self.horn.vertices())
        self._horn_c = 0.5 * (hv.min(0) + hv.max(0))
        self._horn_r = float(np.linalg.norm(hv - self._horn_c, axis=1).max())
        v = np.array(self.head.vertices())
        self._head_c = 0.5 * (v.min(0) + v.max(0))
        self._head_r = float(np.linalg.norm(v - self._head_c, axis=1).max())

    def horn_tf(self, i: int, q: float):
        from reachy_collision.rods import _rz

        F = self.rods.geo.T_motor[i] @ _rz(float(q))
        return coal.Transform3s(F[:3, :3], F[:3, 3])

    def bvh_mm(self, a, ta, b, tb) -> float:
        self._res.clear()
        return coal.distance(a, ta, b, tb, self._req, self._res) * 1e3

    def horn_angle_table(self, step_deg: float = 0.5):
        """Horn-shell and horn-fixed (exact meshes) as functions of each motor angle only."""
        qs = np.deg2rad(np.arange(-90, 90 + 1e-9, step_deg))
        tab = np.zeros((6, 2, len(qs)))
        for i in range(6):
            for k, q in enumerate(qs):
                tf = self.horn_tf(i, q)
                tab[i, 0, k] = self.bvh_mm(self.horn, tf, self.shell, self._I)
                tab[i, 1, k] = self.bvh_mm(self.horn, tf, self.fixed_not_own[i], self._I)
        return qs, tab

    def frame(self, T_body: np.ndarray, joints6, horns: bool = True) -> dict:
        """Clearances [mm] for one pose, each a (mm, pair) tuple: rod_shell, rod_rod, rod_horn, rod_head,
        and with ``horns``: horn_shell, horn_horn, horn_head (exact horn meshes). Plus closure_mm."""
        if horns and not hasattr(self, "horn"):
            self._horn_setup()
        caps = [c for c in self.rods.capsules(T_body, joints6) if not c.name.startswith("horn")]
        X = self.rods.head_in_bd(T_body) @ T_HEAD_XL
        tX = coal.Transform3s(X[:3, :3], X[:3, 3])
        best = {}

        def upd(key, d, pair):
            if key not in best or d < best[key][0]:
                best[key] = (d, pair)

        for c in caps:
            upd("rod_shell", self.dist_mm(c, self.shell), f"{c.name}-shell")
            if c.name.startswith("rod"):  # rod-head: shaft without the last 12 mm before its head ball
                u = (c.b - c.a) / np.linalg.norm(c.b - c.a)
                c2 = Capsule(c.name, c.branch, c.a, c.b - HEAD_END_EXCLUDE * u, c.r)
                upd("rod_head", self.dist_mm(c2, self.head, X), f"{c.name}-head")
        for d, a, b in self.rods.internal(caps):
            upd("rod_rod", d, f"{a}-{b}")
        if horns:
            from reachy_collision.rods import _rz, seg_seg

            tfs = [self.horn_tf(i, q) for i, q in enumerate(joints6)]
            # bounding spheres (broad phase: a query is skipped when its lower bound exceeds the best so far)
            hc = [(T := self.rods.geo.T_motor[i] @ _rz(float(q)))[:3, :3] @ self._horn_c + T[:3, 3]
                  for i, q in enumerate(joints6)]
            head_c = X[:3, :3] @ self._head_c + X[:3, 3]

            def lb_ok(key, lb):
                return key not in best or lb < best[key][0]

            for i in range(6):
                upd("horn_shell", self.bvh_mm(self.horn, tfs[i], self.shell, self._I), f"horn{i + 1}-shell")
                if lb_ok("horn_head", (np.linalg.norm(hc[i] - head_c) - self._horn_r - self._head_r) * 1e3):
                    upd("horn_head", self.bvh_mm(self.horn, tfs[i], self.head, tX), f"horn{i + 1}-head")
                for j in range(i + 1, 6):
                    if lb_ok("horn_horn", (np.linalg.norm(hc[i] - hc[j]) - 2 * self._horn_r) * 1e3):
                        upd("horn_horn", self.bvh_mm(self.horn, tfs[i], self.horn, tfs[j]), f"horn{i + 1}-horn{j + 1}")
                for c in caps:
                    if c.branch != i + 1:
                        d, _, _ = seg_seg(c.a, c.b, hc[i], hc[i])
                        if lb_ok("rod_horn", (d - c.r - self._horn_r) * 1e3):
                            g, tf = self._shape(c)
                            upd("rod_horn", self.bvh_mm(g, tf, self.horn, tfs[i]), f"{c.name}-horn{i + 1}")
        best["closure_mm"] = self.rods.closure_error_mm(T_body, joints6)
        return best
