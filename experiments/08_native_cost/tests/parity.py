"""Parity native (parry3d) vs coal (common.Clearance('mesh')): random poses + the 13 real runs.
Usage: python experiments/08_native_cost/tests/parity.py [N]"""
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "..", "shared"))
from common import BOUNDS, pose_from_q, to_body_frame  # noqa: E402
from glue import build  # noqa: E402

N = int(sys.argv[1]) if len(sys.argv) > 1 else 4000
c, nat = build()
rng = np.random.default_rng(0)
# wide box so that plenty of poses overlap; plus body yaw to exercise the frame change
lo, hi = BOUNDS[:, 0] * 1.5, BOUNDS[:, 1] * 1.5
Q = rng.uniform(lo, hi, (N, 6))
yaw = rng.uniform(-2.5, 2.5, N)


def sdk(q, by):
    Rz = np.eye(4)
    ca, sa = np.cos(by), np.sin(by)
    Rz[:2, :2] = [[ca, -sa], [sa, ca]]
    return Rz @ pose_from_q(q)  # inverse of to_body_frame


def compare(Ts, ys, label):
    ref = np.array([c(to_body_frame(T, y)) * 1e3 for T, y in zip(Ts, ys)])
    d, wh, ws, nrm, pc = nat.clearance_batch(np.array(Ts), np.array(ys))
    diff = np.abs(d - ref)
    k = int(np.argmax(diff))
    print(f"{label}: n={len(ref)} overlapping={int((ref<0).sum())} max|diff|={diff.max():.5f} mm "
          f"(at ref={ref[k]:.2f}) mean={diff.mean():.6f} p99={np.percentile(diff,99):.5f}  >0.1mm: {int((diff>0.1).sum())}")
    return ref, d, wh, ws, nrm, diff


Ts = [sdk(q, y) for q, y in zip(Q, yaw)]
ref, d, wh, ws, nrm, diff = compare(Ts, yaw, "random 4x4")
# xyzrpy entry point must agree with the 4x4 one (zero body yaw)
d6 = nat.clearance_batch(Q, np.zeros(1))[0]
d4 = nat.clearance_batch(np.array([pose_from_q(q) for q in Q]), np.zeros(1))[0]
print(f"xyzrpy vs 4x4: max diff {np.abs(d6-d4).max():.2e} mm")
# witness/normal consistency on separated poses: |wh-ws| == d, normal parallel to wh-ws
sep = d > 0.5
v = wh[sep] - ws[sep]
print(f"separated: |wh-ws|-d max {np.abs(np.linalg.norm(v,axis=1)-d[sep]).max():.2e}, "
      f"normal.(wh-ws)/d min {np.min(np.sum(nrm[sep]*v,axis=1)/d[sep]):.6f}")
# single call equals batch
s = nat.clearance(Ts[0], yaw[0])
print("single==batch:", bool(np.isclose(s[0], d[0])))
# quick-accept: skipped poses return a lower bound that is below the exact distance
dq = nat.clearance_batch(np.array(Ts), yaw, 20.0)[0]
far = dq != d
print(f"quick-accept(20mm): skipped {int(far.sum())}; bound<=exact: {bool(np.all(dq[far] <= d[far] + 1e-9))}; "
      f"all skipped really >20mm: {bool(np.all(d[far] > 20))}")
worst = diff.max()

# 13 real runs (present + target frames)
allmax = 0.0
for f in sorted(glob.glob(os.path.join(HERE, "..", "..", "..", "data", "played_2026-12-16", "*.json"))):
    fr = json.load(open(f))
    Ts, ys = [], []
    for k, byk in (("head_pose", "body_yaw"), ("target_head_pose", "target_body_yaw")):
        for dct in fr:
            p = dct.get(k)
            if not p:
                continue
            by = dct.get(byk) or dct["body_yaw"]
            Ts.append(pose_from_q([p[a] for a in ("x", "y", "z", "roll", "pitch", "yaw")]))
            ys.append(by)
    ref, d, *_, diff = compare(Ts, ys, os.path.basename(f)[:-5].ljust(15))
    i = int(np.argmin(ref))
    print(f"    worst frame: coal {ref[i]:.3f} mm, native {d[i]:.3f} mm")
    allmax = max(allmax, diff.max())
print(f"OVERALL max|diff|: random {worst:.5f} mm, real runs {allmax:.5f} mm")
