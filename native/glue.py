"""Build the native objects from the Python geometry and kinematics.

* ``build()``: the native Clearance from the same convex meshes / placements common.py uses with coal (A3).
* ``build_filter()``: the native Filter (A3b) from a ``reachy_collision`` geometry profile, the daemon's
  kinematics data and a ``FilterConfig``.
"""
import json
import os
import sys
from dataclasses import asdict, fields

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import reachy_collision_native as rcn  # noqa: E402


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


def _placed(piece, T):
    v = np.asarray(piece.vertices, float)
    return (T[:3, :3] @ v.T).T + T[:3, 3]


def profile_vertices(geometry="pollen-coarse"):
    """(head vertices in the SDK head frame, shell pieces in the shell frame, profile) [m]."""
    from reachy_collision.geometry import get_profile

    p = get_profile(geometry)
    if len(p.head) != 1:
        raise ValueError("the native filter takes one convex head piece")
    head = _placed(p.head[0], p.T_head_xl @ p.head[0].T)
    shell = [_placed(s, s.T) for s in p.shell]
    return head, shell, p


def kinematics_data():
    """The daemon's kinematics (reachy_mini assets) in the form the native Filter takes."""
    from importlib.resources import files

    import reachy_mini

    from reachy_collision.kinematics import JOINT_LIMITS, MAX_BODY_YAW, MAX_RELATIVE_YAW

    d = json.load(open(str(files(reachy_mini).joinpath("assets/kinematics_data.json"))))
    branches = [(list(map(float, m["branch_position"])), np.linalg.inv(m["T_motor_world"]).tolist(),
                 1.0 if m["solution"] else -1.0) for m in d["motors"]]
    return dict(motor_arm_length=float(d["motor_arm_length"]), rod_length=float(d["rod_length"]),
                head_z_offset=float(d["head_z_offset"]), branches=branches, joint_limits=JOINT_LIMITS.tolist(),
                max_relative_yaw=float(MAX_RELATIVE_YAW), max_body_yaw=float(MAX_BODY_YAW))


def config_dict(cfg=None, **overrides):
    """FilterConfig (or None for the defaults) -> the native config dict. The Python hooks have no native
    equivalent: ``margin_map`` is refused, ``allowlist`` is replaced by ``allow_tags`` (or Filter.allowlist)."""
    from reachy_collision.filter import FilterConfig

    cfg = cfg or FilterConfig()
    if cfg.margin_map is not None:
        raise ValueError("margin_map is not supported by the native filter (constant margin only)")
    d = {f.name: getattr(cfg, f.name) for f in fields(cfg) if f.name not in ("margin_map", "allowlist")}
    d.update(overrides)
    return d


def build_filter(geometry="pollen-coarse", cfg=None, head_vertices=None, extra_margin_mm=0.0, **overrides):
    """Native Filter for a geometry profile and a FilterConfig.

    ``head_vertices`` replaces the profile's head hull (simplified hull, SDK head frame); its stated inward
    error goes in ``extra_margin_mm``, which is added to the margin."""
    head, shell, p = profile_vertices(geometry)
    if head_vertices is not None:
        head = np.asarray(head_vertices, float)
    d = config_dict(cfg, **overrides)
    d["margin_mm"] = float(d["margin_mm"]) + float(extra_margin_mm)
    kin = kinematics_data()
    # same head radius as the Python filter (segment displacement bound)
    return rcn.Filter(head, shell, np.linalg.inv(p.T_bd0), p.head_radius_m() * 1e3, kin, d)


def run_native(traj, cfg=None, geometry="pollen-coarse", tag=None, filt=None, **overrides):
    """Native counterpart of ``reachy_collision.offline.run``: same rate, same seed, one step per tick.
    Returns (filter, list of per-tick dicts (``Filter.last``), None for missing frames)."""
    dt = np.diff(traj.t)
    rate = 1.0 / float(np.median(dt)) if len(dt) else 50.0
    f = filt or build_filter(geometry, cfg, rate_hz=rate, **overrides)
    ok = ~traj.missing if traj.missing is not None else np.ones(len(traj), bool)
    first = int(np.argmax(ok))
    b0 = float(traj.body_yaw[first])
    f.reset(f.reachable_request(traj.head[first], b0)[0], b0)
    out = []
    for k in range(len(traj)):
        if not ok[k]:
            out.append(None)
            continue
        f.step(traj.head[k], float(traj.body_yaw[k]), float(traj.t[k]), tag or traj.name)
        out.append(f.last)
    return f, out


class NativeEnvelope:
    """``reachy_collision.Envelope`` look-alike backed by the native (parry3d) queries of a Filter.

    Lets the Python reference filter run on the native geometry, which separates the port's own error from
    the coal/parry difference in the parity tests."""

    def __init__(self, filt, geometry="pollen-coarse"):
        from reachy_collision.geometry import get_profile

        self._f = filt
        self.profile = get_profile(geometry)

    def _c(self, t):
        from reachy_collision.envelope import Contact

        return Contact(float(t[0]), np.asarray(t[1]), np.zeros(3), np.asarray(t[2]), "")

    def clearance_body(self, T_body, witness=True):
        c = self._f.contact_body(np.ascontiguousarray(T_body, float))
        return self._c(c) if witness else c[0]

    def contacts_body(self, T_body, within_mm):
        return [self._c(c) for c in self._f.contacts_body(np.ascontiguousarray(T_body, float), within_mm)]
