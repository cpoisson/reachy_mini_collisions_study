"""Pose validation and sampled world-space checks; clearance is in millimetres."""

from dataclasses import dataclass
import math
from typing import Callable

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

Clearance = Callable[[np.ndarray, float], float]
S0_MARGIN_MM = 8.0


def number(value, label):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def vector(value, n, label):
    if not isinstance(value, list) or len(value) != n:
        raise ValueError(f"{label} must be an array of {n} numbers")
    return tuple(number(x, label) for x in value)


def matrix(value):
    if not isinstance(value, list) or len(value) != 4:
        raise ValueError("head must be a 4x4 matrix")
    pose = np.array([vector(row, 4, "head row") for row in value])
    r = pose[:3, :3]
    if (not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0)
            or not math.isclose(np.linalg.det(r), 1.0, abs_tol=1e-6)):
        raise ValueError("head must be a proper rigid transform")
    return pose


@dataclass(frozen=True)
class Target:
    head: np.ndarray
    body_yaw: float
    antennas: tuple[float, float] | None = None


NEUTRAL = Target(np.eye(4), 0.0)  # Do not move antennas during retreat.


def mesh_clearance() -> Clearance:
    from common import Clearance as Mesh, to_body_frame

    mesh = Mesh("mesh")

    def clearance(pose, body_yaw):
        return 1000.0 * mesh(to_body_frame(pose, body_yaw))

    return clearance


def clearance_mm(clearance, target):
    mm = float(clearance(target.head, target.body_yaw))
    if not math.isfinite(mm):
        raise ValueError(f"clearance returned non-finite value: {mm}")
    return mm


class Segment:
    """Linear XYZ/body yaw and SDK 1.15.1 goto's scalar head yaw + residual SLERP."""

    def __init__(self, start, end):
        self.start, self.end = start, end
        rotation = Rotation.from_matrix([start.head[:3, :3], end.head[:3, :3]])
        self.yaw = rotation.as_euler("xyz")[:, 2]
        residual = Rotation.from_euler("z", -self.yaw[:, None]) * rotation
        self.angle = abs(self.yaw[1] - self.yaw[0]) + (residual[0].inv() * residual[1]).magnitude()
        self.residual = Slerp([0, 1], residual)

    def at(self, u):
        if u == 0:
            return self.start
        if u == 1:
            return self.end
        a, b = self.start, self.end
        head = np.eye(4)
        yaw = self.yaw[0] + u * (self.yaw[1] - self.yaw[0])
        head[:3, :3] = (Rotation.from_euler("z", yaw) * self.residual(u)).as_matrix()
        head[:3, 3] = (1 - u) * a.head[:3, 3] + u * b.head[:3, 3]
        antennas = None
        if a.antennas is not None and b.antennas is not None:
            antennas = tuple((1 - u) * x + u * y for x, y in zip(a.antennas, b.antennas))
        return Target(head, (1 - u) * a.body_yaw + u * b.body_yaw, antennas)

    def check(self, clearance, threshold_mm):
        """Include both ends; sample at most 1 mm, 1° head, and 1° yaw apart."""
        a, b = self.start, self.end
        n = math.ceil(max(1, np.linalg.norm(b.head[:3, 3] - a.head[:3, 3]) / 0.001,
                          math.degrees(self.angle), math.degrees(abs(b.body_yaw - a.body_yaw))))
        if n > 1000:
            raise ValueError("segment out of range for a sampled safety check")
        for i in range(n + 1):
            mm = clearance_mm(clearance, self.at(i / n))
            if mm < threshold_mm:
                raise ValueError(f"segment rejected at {i}/{n}: {mm:.3f} mm < {threshold_mm:g} mm")
