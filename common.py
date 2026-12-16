"""Shared geometry / kinematics helpers for the Reachy Mini head-shell envelope study.

Conventions
-----------
* A "relative pose" q = (x, y, z, roll, pitch, yaw) [m, rad] is the SDK head pose
  (same convention as reachy_mini.utils.create_head_pose, i.e. head_z_offset removed,
  extrinsic xyz euler) expressed in the frame of the ROTATING body (body_yaw = 0).
  The shell colliders live on link body_down_3dprint, child of joint yaw_body, so the
  head/shell distance only depends on q (relative yaw), never on absolute body yaw.
* Ground truth clearance = coal distance between the head collider and the shell
  colliders, for two geometric models:
    - "simple": exactly Placo's collision model (robot_simple_collision.urdf:
      head cylinder r=49 mm l=140 mm vs 2 discs + 2 boxes on the shell).
    - "mesh":   the coarse convex decomposition shipped in assets/collision/coarse
      (commented out in the URDF), closer to the real printed parts.
* Reachability = Rust analytical IK returns finite joints inside the URDF limits
  (= motor limits in hardware_config.yaml).
"""

from __future__ import annotations

import json
import os
from functools import lru_cache
from importlib.resources import files

import coal
import numpy as np
import reachy_mini
from reachy_mini_rust_kinematics import ReachyMiniRustKinematics
from scipy.spatial.transform import Rotation as Rot

PKG = os.path.dirname(reachy_mini.__file__)
URDF_DIR = os.path.join(PKG, "descriptions/reachy_mini/urdf")
COARSE = os.path.join(URDF_DIR, "assets/collision/coarse")
HEAD_Z_OFFSET = 0.177
DIMS = ["x", "y", "z", "roll", "pitch", "yaw"]

# URDF joint limits for stewart_1..6 (rad)
STEWART_LIMITS = np.array(
    [
        [-0.837758, 1.39626],
        [-1.39626, 1.22173],
        [-0.837758, 1.39626],
        [-1.39626, 0.837758],
        [-1.22173, 1.39626],
        [-1.39626, 0.837758],
    ]
)


def pose_from_q(q) -> np.ndarray:
    x, y, z, r, p, yw = q
    T = np.eye(4)
    T[:3, :3] = Rot.from_euler("xyz", [r, p, yw]).as_matrix()
    T[:3, 3] = [x, y, z]
    return T


def q_from_pose(T) -> np.ndarray:
    return np.r_[T[:3, 3], Rot.from_matrix(T[:3, :3]).as_euler("xyz")]


def to_body_frame(T_sdk: np.ndarray, body_yaw: float) -> np.ndarray:
    """SDK world pose + body yaw -> pose relative to the rotating body."""
    Rz = np.eye(4)
    Rz[:3, :3] = Rot.from_euler("z", -body_yaw).as_matrix()
    return Rz @ T_sdk


# ----------------------------------------------------------------- kinematics
class RustIK:
    def __init__(self):
        data = json.load(open(str(files(reachy_mini).joinpath("assets/kinematics_data.json"))))
        self.kin = ReachyMiniRustKinematics(data["motor_arm_length"], data["rod_length"])
        for m in data["motors"]:
            self.kin.add_branch(m["branch_position"], np.linalg.inv(m["T_motor_world"]), 1 if m["solution"] else -1)

    def ik(self, T_rel: np.ndarray, body_yaw: float = 0.0) -> np.ndarray:
        P = T_rel.copy()
        P[2, 3] += HEAD_Z_OFFSET
        return np.array(self.kin.inverse_kinematics(P.tolist(), body_yaw))

    def reachable(self, T_rel: np.ndarray) -> bool:
        j = self.ik(T_rel)
        return bool(np.all(np.isfinite(j)) and np.all(j >= STEWART_LIMITS[:, 0]) and np.all(j <= STEWART_LIMITS[:, 1]))


# ------------------------------------------------------------------- geometry
def _se3(M) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = M.rotation
    T[:3, 3] = M.translation
    return T


def _urdf_T(xyz, rpy) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rot.from_euler("xyz", rpy).as_matrix()  # URDF rpy = fixed-axis XYZ
    T[:3, 3] = xyz
    return T


@lru_cache(maxsize=1)
def frame_constants():
    """Constant transforms extracted once from the Placo/pinocchio model.

    Returns T_bd0 (world->body_down at yaw 0), T_head_xl (head frame -> xl_330 link),
    and the simple-model geometry placements (in body_down / xl_330 frames)."""
    import pinocchio as pin
    import placo

    robot = placo.RobotWrapper(os.path.join(URDF_DIR, "robot_simple_collision.urdf"), 0)
    robot.update_kinematics()
    m, d = robot.model, robot.model.createData()
    q = robot.state.q.copy()
    pin.forwardKinematics(m, d, q)
    pin.updateFramePlacements(m, d)
    gm = robot.collision_model
    gd = gm.createData()
    pin.updateGeometryPlacements(m, d, gm, gd)
    fid = lambda n: m.getFrameId(n)  # noqa: E731
    T_bd = _se3(d.oMf[fid("body_down_3dprint")])
    T_xl = _se3(d.oMf[fid("xl_330")])
    T_head = _se3(d.oMf[fid("head")])
    yaw = robot.get_joint("yaw_body")
    assert abs(yaw) < 1e-9
    shell = []
    head = None
    for i, g in enumerate(gm.geometryObjects):
        Tg = _se3(gd.oMg[i])
        if g.name.startswith("xl_330"):
            head = (g.geometry, np.linalg.inv(T_xl) @ Tg)
        else:
            shell.append((g.geometry, np.linalg.inv(T_bd) @ Tg))
    return dict(T_bd0=T_bd, T_head_xl=np.linalg.inv(T_head) @ T_xl, shell=shell, head=head)


def _convex(path):
    loader = coal.MeshLoader()
    bvh = loader.load(path, np.ones(3))
    bvh.buildConvexHull(True, "Qt")
    return bvh.convex


class Clearance:
    """min distance head <-> shell for a relative head pose (coal, GJK/EPA)."""

    def __init__(self, model: str = "simple"):
        c = frame_constants()
        self.model = model
        self.T_bd0_inv = np.linalg.inv(c["T_bd0"])
        self.T_head_xl = c["T_head_xl"]
        if model == "simple":
            self.shell = [(g, T) for g, T in c["shell"]]
            g, T = c["head"]
            self.head = [(g, T)]
        elif model == "mesh":
            # placements taken from the commented-out block of robot_simple_collision.urdf
            T_shell = _urdf_T([0, 0, 0.195], [5.72119e-18, 0, -3.14159])
            self.shell = [
                (_convex(os.path.join(COARSE, f"body_top_3dprint_collider_{s}.stl")), T_shell)
                for s in ["front_0", "front_1", "front_2", "back_0", "back_1", "back_2", "back_3"]
            ]
            T_h = _urdf_T([-0.0535717, -0.0190178, 0.0256147], [1.79194, -1.01151, -1.23139])
            self.head = [(_convex(os.path.join(COARSE, "head_one_3dprint_collider_0.stl")), T_h)]
        else:
            raise ValueError(model)
        self.req = coal.DistanceRequest()
        self.res = coal.DistanceResult()

    def head_in_body(self, T_rel: np.ndarray) -> np.ndarray:
        """xl_330 link pose expressed in body_down frame."""
        T_w_head = T_rel.copy()
        T_w_head[2, 3] += HEAD_Z_OFFSET
        return self.T_bd0_inv @ T_w_head @ self.T_head_xl

    def __call__(self, T_rel: np.ndarray) -> float:
        T_bd_xl = self.head_in_body(T_rel)
        dmin = np.inf
        for gh, Th in self.head:
            Tw_h = T_bd_xl @ Th
            th = coal.Transform3s(Tw_h[:3, :3], Tw_h[:3, 3])
            for gs, Ts in self.shell:
                ts = coal.Transform3s(Ts[:3, :3], Ts[:3, 3])
                self.res.clear()
                dd = coal.distance(gh, th, gs, ts, self.req, self.res)
                if dd < dmin:
                    dmin = dd
        return float(dmin)


# ------------------------------------------------------------- ground truth
class GroundTruth:
    def __init__(self):
        self.ik = RustIK()
        self.simple = Clearance("simple")
        self.mesh = Clearance("mesh")

    def __call__(self, q):
        T = pose_from_q(q)
        return self.ik.reachable(T), self.simple(T), self.mesh(T)


def eval_many(qs, gt: GroundTruth | None = None):
    gt = gt or GroundTruth()
    out = np.zeros((len(qs), 3))
    for i, q in enumerate(qs):
        r, s, m = gt(q)
        out[i] = (r, s, m)
    return out  # columns: reachable, d_simple, d_mesh


# Default workspace box used for random sampling (SDK documented-ish ranges, a bit wider)
BOUNDS = np.array(
    [
        [-0.03, 0.03],  # x
        [-0.03, 0.03],  # y
        [-0.05, 0.03],  # z
        np.deg2rad([-40, 40]),  # roll
        np.deg2rad([-40, 40]),  # pitch
        np.deg2rad([-80, 80]),  # relative yaw
    ]
)
