"""Projection quality: run a per-tick filter over the suspect moves (and all motion)
and measure (1) GT clearance of the filtered output, (2) deviation from the request.

Filters (margin 3 mm, model given by --model):
  bisect-table : out = largest step from previous output toward the target (table, 8 bisections)
  grad-table   : push the target along the table gradient (slides along the boundary)
  bisect-exact : same as bisect-table but with the exact coal distance (reference)
Usage: python project_eval.py --model simple"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse

import numpy as np

import motions
from common import Clearance, pose_from_q, q_from_pose, to_body_frame
from envelope import TableEnvelope

ap = argparse.ArgumentParser()
ap.add_argument("--model", default="simple")
a = ap.parse_args()
M = 3.0
tab = TableEnvelope(f"{RES}/table_{a.model}_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", M,
                    {"simple": 0.14, "mesh": 0.59}[a.model], "linear")
ex = Clearance(a.model)
S = np.array([1e3, 1e3, 1e3, 180 / np.pi, 180 / np.pi, 180 / np.pi])  # SI -> mm/deg


class Exact:
    margin = M

    def clearance_q(self, q):
        return ex(pose_from_q(np.asarray(q) / S)) * 1e3

    project_q = TableEnvelope.project_q


def run(env, Q, mode):
    out, prev = [], Q[0] * 0
    for q in Q:
        q = list(q)
        if mode == "grad":
            o = env.gradient_project_q(q, iters=6)
            if env.clearance_q(o) < M:  # fall back to bisection when the gradient step fails
                o, _ = env.project_q(o, prev)
        else:
            o, _ = env.project_q(q, prev)
        out.append(o)
        prev = o
    return np.array(out)


print(f"model={a.model}: per move -> output min GT clearance [mm] | max deviation pos [mm] / rot [deg] on modified frames | lag frames")
print(f"{'move':24s} {'filter':13s} {'minGT':>6s} {'<0 fr':>5s} {'dev mm':>7s} {'dev deg':>7s} {'mod fr':>6s}")
for n in motions.SUSPECTS:
    t, T, by = motions.with_entry_blend(*motions.load(n))
    Q = np.array([q_from_pose(to_body_frame(Mx, b)) for Mx, b in zip(T, by)]) * S
    for name, env, mode in [("bisect-table", tab, "bisect"), ("grad-table", tab, "grad"), ("bisect-exact", Exact(), "bisect")]:
        O = run(env, Q, mode)
        d = np.array([ex(pose_from_q(o / S)) * 1e3 for o in O])
        dev = np.abs(O - Q)
        mod = dev.max(1) > 1e-6
        print(f"{n:24s} {name:13s} {d.min():6.1f} {np.sum(d < 0):5d} {dev[:, :3].max():7.1f} {dev[:, 3:].max():7.1f} {mod.sum():6d}")
