"""Sanity checks: frame conventions, simple-model clearance == Placo's own distance,
Rust IK == Placo IK, and body-yaw invariance of the clearance."""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import numpy as np
import pinocchio as pin
from reachy_mini.kinematics.placo_kinematics import PlacoKinematics

from common import URDF_DIR, Clearance, RustIK, pose_from_q, BOUNDS, to_body_frame

rng = np.random.default_rng(0)
pk = PlacoKinematics(URDF_DIR, check_collision=False)  # unconstrained IK so we can probe colliding poses too
pk_col = PlacoKinematics(URDF_DIR, check_collision=True)
gm = pk_col.robot_ik.collision_model
simple, mesh, rik = Clearance("simple"), Clearance("mesh"), RustIK()

print("neutral clearance simple/mesh [mm]:", 1e3 * simple(np.eye(4)), 1e3 * mesh(np.eye(4)))

errs_pose, errs_d, errs_j = [], [], []
for k in range(60):
    q = rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1]) * 0.6
    by = rng.uniform(-1.0, 1.0)
    T_rel = pose_from_q(q)
    T_sdk = to_body_frame(T_rel, -by)  # world pose with body yaw by
    j = pk.ik(T_sdk, body_yaw=by, no_iterations=40)
    if j is None:
        continue
    Th = pk.robot_ik.get_T_world_frame("head").copy()
    Th[2, 3] -= 0.177
    errs_pose.append(np.abs(Th - T_sdk).max())
    if errs_pose[-1] > 1e-4:  # not converged / out of reach
        continue
    # placo/pinocchio distance with the same q on the collision model
    q_state = pk.robot_ik.state.q.copy()
    m = pk_col.robot_ik.model
    data, cd = m.createData(), gm.createData()
    pin.computeDistances(m, data, gm, cd, q_state)
    d_pin = min(r.min_distance for r in cd.distanceResults)
    errs_d.append(abs(d_pin - simple(T_rel)))
    jr = rik.ik(T_sdk, body_yaw=by)
    errs_j.append(np.abs(np.array(j[1:]) - jr).max())

print(f"placo head pose err max {max(errs_pose):.2e} (n={len(errs_pose)})")
print(f"simple clearance vs pinocchio.computeDistances max abs err {max(errs_d):.2e} m (n={len(errs_d)})")
print(f"Rust IK vs Placo IK joints max abs err {max(errs_j):.2e} rad")
