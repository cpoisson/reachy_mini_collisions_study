"""Build the native objects from the Python geometry and kinematics (study entry point).

* ``build()``: the native Clearance from the same convex meshes / placements common.py uses with coal (A3).
* everything else (``build_filter``, ``build_v2``, ``run_native``, ``NativeEnvelope``, ...) lives in
  ``reachy_collision/_native.py`` and is re-exported here.
"""
import os
import sys

import numpy as np

_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
sys.path[:0] = [_ROOT, os.path.join(_ROOT, "experiments", "shared")]
import reachy_collision_native as rcn  # noqa: E402
from reachy_collision._native import (  # noqa: E402,F401
    V2_CAUSAL_DEFAULTS, NativeEnvelope, build_filter, build_v2, config_dict, kinematics_data, profile_vertices,
    run_native, v2_config_dict)


def build(coal_clearance=None):
    from common import HEAD_Z_OFFSET, Clearance

    c = coal_clearance or Clearance("mesh")
    pts = lambda g: np.asarray(g.points(), dtype=float)  # noqa: E731
    hom = lambda g: np.c_[pts(g), np.ones(len(g.points()))].T  # noqa: E731
    ((gh, Th),) = c.head
    head = (c.T_head_xl @ Th @ hom(gh)).T[:, :3]
    shell = [(Ts @ hom(g)).T[:, :3] for g, Ts in c.shell]
    nat = rcn.Clearance(head, shell, c.T_bd0_inv, HEAD_Z_OFFSET)
    return c, nat
