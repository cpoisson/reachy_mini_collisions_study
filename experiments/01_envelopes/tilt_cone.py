"""Is the boundary a tilt cone? Test against the mesh model and the 13 labelled moves.

Tilt of the head = angle between head z-axis and body z-axis (combines roll and pitch);
tilt direction phi = azimuth of the head z-axis tip in the body frame
(phi=0: head down / pitch>0, 90: roll<0, 180: head up / pitch<0, 270: roll>0).
1. Mesh-model limit theta_max(phi, z): bisection on tilt along each direction (x=y=yaw=0).
2. For each labelled move: worst frame by tilt margin  theta - theta_max(phi, z).
Usage: python tilt_cone.py"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import glob
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from common import Clearance, pose_from_q, q_from_pose, to_body_frame

MARGIN = 3.0
mesh = Clearance("mesh")
PHI = np.arange(0, 360, 15)
ZS = np.array([10, 0, -10, -20, -30, -40]) * 1e-3


def tilt_pose(theta, phi, z):
    axis = np.array([-np.sin(np.deg2rad(phi)), np.cos(np.deg2rad(phi)), 0.0])  # tip moves toward phi
    T = np.eye(4)
    T[:3, :3] = Rot.from_rotvec(axis * np.deg2rad(theta)).as_matrix()
    T[2, 3] = z
    return T


def theta_max(phi, z):
    lo, hi = 0.0, 60.0
    if mesh(tilt_pose(0, phi, z)) * 1e3 < MARGIN:
        return 0.0
    for _ in range(20):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if mesh(tilt_pose(mid, phi, z)) * 1e3 >= MARGIN else (lo, mid)
    return lo


TM = np.array([[theta_max(p, z) for p in PHI] for z in ZS])
print(f"mesh-model tilt limit theta_max [deg] (margin {MARGIN} mm, x=y=yaw=0); rows z, cols phi")
print("z mm  " + " ".join(f"{p:4.0f}" for p in PHI))
for z, row in zip(ZS, TM):
    print(f"{z*1e3:4.0f}  " + " ".join(f"{v:4.0f}" for v in row))
print("phi: 0 = head down (pitch>0), 90 = roll<0, 180 = head up (pitch<0), 270 = roll>0")


def tilt_of(q):
    R = Rot.from_euler("xyz", q[3:]).as_matrix()
    zt = R[:, 2]
    return np.rad2deg(np.arccos(np.clip(zt[2], -1, 1))), np.rad2deg(np.arctan2(zt[1], zt[0])) % 360


def tm_interp(phi, z):
    zi = np.clip(np.interp(-z, -ZS, np.arange(len(ZS))), 0, len(ZS) - 1)
    pp = np.r_[PHI, 360]
    rows = np.c_[TM, TM[:, :1]]
    a = np.array([np.interp(phi, pp, r) for r in rows])
    return np.interp(zi, np.arange(len(ZS)), a)


LAB = json.load(open(f"{RES}/real_eval_m3.json"))
print(f"\n{'move':14s} {'label':10s} {'max tilt':>8s} {'at phi':>6s} | worst cone margin: tilt-limit (deg), tilt, phi, z  | mesh min")
for f in sorted(glob.glob(f"{ROOT}/data/played_2026-12-16/*.json")):
    n = os.path.basename(f)[:-5]
    fr = json.load(open(f))
    Q = [q_from_pose(to_body_frame(pose_from_q([d["head_pose"][k] for k in ("x", "y", "z", "roll", "pitch", "yaw")]),
                                   d["body_yaw"])) for d in fr]
    tp = np.array([tilt_of(q) for q in Q])
    zz = np.array([q[2] for q in Q])
    cm = np.array([t - tm_interp(p, z) for (t, p), z in zip(tp, zz)])
    k, km = int(np.argmax(tp[:, 0])), int(np.argmax(cm))
    print(f"{n:14s} {LAB[n]['label']:10s} {tp[k,0]:8.1f} {tp[k,1]:6.0f} | {cm[km]:+6.1f}  {tp[km,0]:5.1f} {tp[km,1]:4.0f} {zz[km]*1e3:5.0f} | "
          f"{LAB[n]['worst_mesh_mm']:6.1f}")
np.savez(f"{RES}/tilt_cone.npz", PHI=PHI, ZS=ZS, TM=TM)
