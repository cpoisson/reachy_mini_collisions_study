"""Per-call cost of the candidates (median / p99, single thread, Python as in the daemon).

Inputs are what the daemon has at IK time: 4x4 numpy head pose + body yaw, taken
from the real-motion set (experiments/01_envelopes/results/trajectories.npz) in sequence (warm starts as in
a 50 Hz loop). Every candidate is timed including its own pose conversion.
Usage: OMP_NUM_THREADS=1 python bench.py [--n 20000] [--json out.json]
Candidates whose dependencies are missing (e.g. placo on the robot) are skipped."""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse
import json
import os
import platform
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402

from envelope import CapsuleProxy, TableEnvelope, rel_q  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=20000)
ap.add_argument("--json", default=None)
ap.add_argument("--table", default=f"{RES}/table_simple_z-roll-pitch-yaw_5-5-5-5.npz")
ap.add_argument("--table5", default=f"{RES}/table_simple_x-z-roll-pitch-yaw_8-5-5-5-5.npz")
ap.add_argument("--table6", default=f"{RES}/table_simple_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz")
ap.add_argument("--proxy", default=f"{RES}/proxy_simple.npz")
ap.add_argument("--traj", default=f"{RES}/trajectories.npz")
a = ap.parse_args()

tr = np.load(a.traj)
Q = tr["q"][: a.n]
rng = np.random.default_rng(0)
BY = np.cumsum(rng.normal(0, 0.002, len(Q)))  # slowly varying body yaw


def pose(q):
    x, y, z, r, p, yw = q
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(yw), np.sin(yw)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def world(q, by):
    c, s = np.cos(by), np.sin(by)
    Rz = np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    return Rz @ pose(q)


POSES = [world(q, b) for q, b in zip(Q, BY)]
results = {}


def bench(name, fn, n=None):
    n = min(n or len(POSES), len(POSES))
    for i in range(min(200, n)):  # warm-up
        fn(POSES[i], BY[i])
    ts = np.empty(n)
    pc = time.perf_counter_ns
    for i in range(n):
        t0 = pc()
        fn(POSES[i], BY[i])
        ts[i] = pc() - t0
    ts /= 1e3
    results[name] = dict(median_us=float(np.median(ts)), p99_us=float(np.percentile(ts, 99)), n=n)
    print(f"{name:52s} median {np.median(ts):9.2f} us   p99 {np.percentile(ts, 99):9.2f} us   (n={n})", flush=True)


# (b) analytical Rust IK exactly as the daemon calls it (inverse_kinematics_safe)
try:
    from reachy_mini.kinematics.analytical_kinematics import AnalyticalKinematics

    ak = AnalyticalKinematics(automatic_body_yaw=True)
    bench("b  AnalyticalKinematics.ik (Rust, daemon default)", lambda T, by: ak.ik(T, body_yaw=by))
    ak2 = AnalyticalKinematics(automatic_body_yaw=False)
    bench("b' AnalyticalKinematics.ik (no auto body yaw)", lambda T, by: ak2.ik(T, body_yaw=by))
except Exception as e:  # noqa: BLE001
    print("skip analytical:", e)

# (c) table
for path, lab in [(a.table, "4D z,r,p,yaw 5mm/5deg"), (a.table5, "5D x,z,r,p,yaw"), (a.table6, "6D x,y,z,r,p,yaw")]:
    if not os.path.exists(path):
        continue
    for mode in ["linear", "cellmin"]:
        te = TableEnvelope(path, 3.0, 0.0, mode)
        bench(f"c  table {lab} {mode}: check", lambda T, by, te=te: te.clearance(T, by))
    te = TableEnvelope(path, 3.0, 0.0, "linear")
    anchor = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    def check_project(T, by, te=te):
        q = rel_q(T, by)
        if te.clearance_q(q) < te.margin:
            return te.project_q(q, anchor, iters=8)
        return q

    bench(f"c  table {lab} linear: check+project (8 bisections if unsafe)", check_project)
    # projection only, on unsafe inputs
    uns = [i for i in range(len(POSES)) if te.clearance(POSES[i], BY[i]) < 3.0][:5000]
    if uns:
        P2, B2 = [POSES[i] for i in uns], [BY[i] for i in uns]
        ts = []
        for T, by in zip(P2, B2):
            t0 = time.perf_counter_ns()
            te.project_q(rel_q(T, by), anchor, iters=8)
            ts.append((time.perf_counter_ns() - t0) / 1e3)
        results[f"c  table {lab} project only (unsafe inputs)"] = dict(median_us=float(np.median(ts)), p99_us=float(np.percentile(ts, 99)), n=len(ts))
        print(f"{'c  table '+lab+' project only (unsafe inputs)':52s} median {np.median(ts):9.2f} us   p99 {np.percentile(ts, 99):9.2f} us   (n={len(ts)})")

# (d) proxy
if os.path.exists(a.proxy):
    px = CapsuleProxy(a.proxy, 3.0)
    bench(f"d  proxy capsule vs {len(px.P)} spheres (numpy)", lambda T, by: px.clearance(T, by))

# exact distance with coal on Placo's primitives / coarse meshes (no IK)
try:
    from common import Clearance, to_body_frame

    for m in ["simple", "mesh"]:
        cl = Clearance(m)
        bench(f"x  exact coal distance, {m} model", lambda T, by, cl=cl: cl(to_body_frame(T, by)), n=5000)
except Exception as e:  # noqa: BLE001
    print("skip coal:", e)

# (e) tiny MLP forward (cost only): 4 -> 64 -> 64 -> 1, tanh
W1, W2, W3 = rng.normal(size=(64, 4)), rng.normal(size=(64, 64)), rng.normal(size=(1, 64))
b1, b2 = np.zeros(64), np.zeros(64)


def mlp(T, by):
    q = rel_q(T, by)
    h = np.tanh(W1 @ np.array((q[2], q[3], q[4], q[5])) + b1)
    h = np.tanh(W2 @ h + b2)
    return float((W3 @ h)[0])


bench("e  MLP 4-64-64-1 forward (numpy, cost only)", mlp)

# (a) Placo IK (+ collision constraint) as the daemon would call it
try:
    import reachy_mini
    from reachy_mini.kinematics.placo_kinematics import PlacoKinematics

    urdf = os.path.join(os.path.dirname(reachy_mini.__file__), "descriptions/reachy_mini/urdf")
    pk0 = PlacoKinematics(urdf, check_collision=False)
    bench("a' Placo IK, no collision", lambda T, by: pk0.ik(T, body_yaw=by), n=5000)
    pk = PlacoKinematics(urdf, check_collision=True)
    bench("a  Placo IK + self-collision constraint", lambda T, by: pk.ik(T, body_yaw=by), n=5000)
    bench("a+ Placo IK+collision + compute_collision(5mm)", lambda T, by: (pk.ik(T, body_yaw=by), pk.compute_collision()), n=3000)
except Exception as e:  # noqa: BLE001
    print("skip placo:", e)

meta = dict(machine=platform.machine(), processor=platform.processor(), python=platform.python_version())
print(meta)
if a.json:
    json.dump(dict(meta=meta, results=results), open(a.json, "w"), indent=1)
