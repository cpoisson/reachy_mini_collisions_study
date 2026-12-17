"""Build the native Clearance from the same convex meshes / placements common.py uses with coal."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import reachy_collision_native as rcn  # noqa: E402
from common import HEAD_Z_OFFSET, Clearance  # noqa: E402


def build(coal_clearance: Clearance | None = None):
    c = coal_clearance or Clearance("mesh")
    pts = lambda g: np.asarray(g.points(), dtype=float)  # noqa: E731
    hom = lambda g: np.c_[pts(g), np.ones(len(g.points()))].T  # noqa: E731
    ((gh, Th),) = c.head
    head = (c.T_head_xl @ Th @ hom(gh)).T[:, :3]
    shell = [(Ts @ hom(g)).T[:, :3] for g, Ts in c.shell]
    nat = rcn.Clearance(head, shell, c.T_bd0_inv, HEAD_Z_OFFSET)
    return c, nat
