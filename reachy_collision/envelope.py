"""Signed head/shell clearance (GJK distance, EPA penetration depth) with witness points and normal."""

from __future__ import annotations

from typing import NamedTuple

import numpy as np

from .frames import world_to_body
from .geometry import GeometryProfile, get_profile


class Contact(NamedTuple):
    """Result of a clearance query.

    signed_mm     : signed distance [mm]; negative = penetration depth (EPA).
    witness_head  : closest (or deepest) point on the head, body frame [m].
    witness_shell : closest point on the shell piece, body frame [m].
    normal        : unit vector, body frame, pointing from the shell toward the head: translating the
                    head along it increases the clearance (to first order, by the same amount).
    piece         : name of the shell piece that realises the minimum.
    """

    signed_mm: float
    witness_head: np.ndarray
    witness_shell: np.ndarray
    normal: np.ndarray
    piece: str


class Envelope:
    """Head/shell clearance for a geometry profile.

    ``clearance(pose, body_yaw)`` takes the SDK world head pose (4x4, as given to ``set_target``) and the
    body yaw actually used by the kinematics. ``clearance_body(T_body)`` takes the pose already in the
    rotating body frame. A bounding-sphere broad phase per shell piece skips pieces that cannot hold the
    minimum (a sphere-sphere signed distance is a lower bound of the signed distance of their contents).
    """

    def __init__(self, geometry: str | GeometryProfile = "pollen-coarse", expect_pin: dict | None = None):
        import coal

        self._coal = coal
        self.profile = get_profile(geometry)
        if expect_pin is not None:
            pin = self.profile.pin
            for k, v in expect_pin.items():
                if v is not None and pin.get(k) != v:
                    raise ValueError(f"geometry pin mismatch on {k}: expected {v!r}, got {pin.get(k)!r}")
        p = self.profile
        self._T_bd0 = p.T_bd0
        self._T_bd0_inv = np.linalg.inv(p.T_bd0)
        self._Tz = p.head_z_offset
        self._head = [(h.convex, p.T_head_xl @ h.T, p.T_head_xl[:3, :3] @ h.center + p.T_head_xl[:3, 3], h.radius)
                      for h in p.head]  # placements in the SDK head frame
        self._shell = [(s.name, s.convex, coal.Transform3s(s.T[:3, :3], s.T[:3, 3]), s.center, s.radius)
                       for s in p.shell]
        self._req = coal.DistanceRequest()
        self._res = coal.DistanceResult()
        self.calls = 0  # narrow-phase calls (for cost accounting)

    @property
    def pin(self) -> dict:
        return self.profile.pin

    def _head_in_shell(self, T_body: np.ndarray) -> np.ndarray:
        """SDK head frame (body-frame pose) -> 4x4 in the shell link frame."""
        T = np.array(T_body, dtype=float, copy=True)
        T[2, 3] += self._Tz
        return self._T_bd0_inv @ T

    def _to_body(self, p_shell: np.ndarray) -> np.ndarray:
        q = self._T_bd0[:3, :3] @ p_shell + self._T_bd0[:3, 3]
        q[2] -= self._Tz
        return q

    def clearance_body(self, T_body: np.ndarray, witness: bool = True) -> Contact | float:
        coal = self._coal
        X = self._head_in_shell(T_body)
        best = (np.inf, None, None, None, "")
        for gh, Th, ch, rh in self._head:
            Xh = X @ Th
            th = coal.Transform3s(Xh[:3, :3], Xh[:3, 3])
            c_h = X[:3, :3] @ ch + X[:3, 3]
            lbs = sorted(((float(np.linalg.norm(c_h - cs)) - rh - rs, i) for i, (_, _, _, cs, rs) in enumerate(self._shell)))
            for lb, i in lbs:
                if lb >= best[0]:
                    break
                name, gs, ts, _, _ = self._shell[i]
                self._res.clear()
                d = coal.distance(gh, th, gs, ts, self._req, self._res)
                self.calls += 1
                if d < best[0]:
                    best = (d, self._res.getNearestPoint1().copy(), self._res.getNearestPoint2().copy(),
                            self._res.normal.copy(), name) if witness else (d, None, None, None, name)
        if not witness:
            return best[0] * 1e3
        d, p1, p2, n, name = best
        nb = -(self._T_bd0[:3, :3] @ n)  # coal's normal points from the head to the shell
        return Contact(float(d * 1e3), self._to_body(p1), self._to_body(p2), nb / np.linalg.norm(nb), name)

    def contacts_body(self, T_body: np.ndarray, within_mm: float) -> list[Contact]:
        """Contacts with every shell piece whose signed distance is within ``within_mm`` of the minimum,
        sorted by distance (used by the filter's projection when the head is pinched between pieces)."""
        coal = self._coal
        X = self._head_in_shell(T_body)
        out = []
        for gh, Th, ch, rh in self._head:
            Xh = X @ Th
            th = coal.Transform3s(Xh[:3, :3], Xh[:3, 3])
            c_h = X[:3, :3] @ ch + X[:3, 3]
            for name, gs, ts, cs, rs in self._shell:
                if out and float(np.linalg.norm(c_h - cs)) - rh - rs > min(o[0] for o in out) + within_mm * 1e-3:
                    continue
                self._res.clear()
                d = coal.distance(gh, th, gs, ts, self._req, self._res)
                self.calls += 1
                out.append((d, self._res.getNearestPoint1().copy(), self._res.getNearestPoint2().copy(),
                            self._res.normal.copy(), name))
        dmin = min(o[0] for o in out)
        res = []
        for d, p1, p2, n, name in sorted(out, key=lambda o: o[0]):
            if d <= dmin + within_mm * 1e-3:
                nb = -(self._T_bd0[:3, :3] @ n)
                res.append(Contact(float(d * 1e3), self._to_body(p1), self._to_body(p2), nb / np.linalg.norm(nb), name))
        return res

    def clearance(self, pose: np.ndarray, body_yaw: float = 0.0) -> Contact:
        """Signed clearance for a world head pose and the body yaw used by the kinematics."""
        return self.clearance_body(world_to_body(pose, body_yaw))

    def distance_mm(self, pose: np.ndarray, body_yaw: float = 0.0) -> float:
        """Signed clearance only [mm] (no witness copy)."""
        return self.clearance_body(world_to_body(pose, body_yaw), witness=False)
