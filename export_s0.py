"""Export prefiltered trajectories for the S0 robot demo (ticket S0, issue #10).

For each move: the requested trajectory (dataset targets at 50 Hz) and the filtered one (reference filter,
coarse geometry, conservative 8 mm margin), as demo/s0/<move>.<kind>.json with schema
reachy-collision-trajectory/1. A player sends each frame through set_target(head, antennas, body_yaw).

Usage: HF_HUB_OFFLINE=1 python export_s0.py [--margin 8]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess

import numpy as np

from reachy_collision import Envelope
from reachy_collision.filter import FilterConfig
from reachy_collision.kinematics import Kinematics
from reachy_collision.moves import KNOWN_HITS, load_move
from reachy_collision.offline import metrics, run

MOVES = ["fear1", "lonely1", "dying1", "dance2", "dance3", "side_peekaboo", "helpful1", "headbanger_combo"]

ap = argparse.ArgumentParser()
ap.add_argument("--margin", type=float, default=8.0)
ap.add_argument("--out", default="demo/s0")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

env = Envelope("pollen-coarse")
kin = Kinematics()
git = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
dirty = subprocess.run(["git", "status", "--porcelain", "--", "reachy_collision", "export_s0.py"],
                       capture_output=True, text=True).stdout.strip()
filt = {"margin_mm": a.margin, "geometry": env.pin["profile"], "geometry_hash": env.pin["sha256"],
        "git": git + ("-dirty" if dirty else "")}


def num(x, nd=6):
    x = float(x)
    return round(x, nd) if math.isfinite(x) else None


def frame(t, T, by, ant, c, mod):
    return {"t": num(t, 4), "head": [[num(v) for v in row] for row in np.asarray(T)],
            "body_yaw": num(by), "antennas": [num(v) for v in (ant if ant is not None else [0.0, 0.0])],
            "clearance_mm": num(c, 2), "modified": bool(mod)}


def doc(name, source, kind, frames):
    return {"schema": "reachy-collision-trajectory/1", "move": name, "source": source, "kind": kind,
            "known_hit": name in KNOWN_HITS, "filter": filt if kind == "filtered" else None, "rate_hz": 50,
            "frames": frames}


summary = []
for name in MOVES:
    tr = load_move(name)
    f, res = run(tr, FilterConfig(margin_mm=a.margin), env, kin, tag=name)
    m = metrics(f, tr, res)
    req, flt = [], []
    for k, r in enumerate(res):
        # requested: the dataset target, with its clearance at the body yaw the IK resolves
        j = kin.ik(tr.head[k], tr.body_yaw[k])
        by = j[0] if np.isfinite(j[0]) else tr.body_yaw[k]
        req.append(frame(tr.t[k], tr.head[k], tr.body_yaw[k], tr.antennas[k],
                         env.clearance(tr.head[k], by).signed_mm, False))
        d_lin, d_ang = (np.linalg.norm(r.pose[:3, 3] - tr.head[k][:3, 3]),
                        np.linalg.norm(r.pose[:3, :3] - tr.head[k][:3, :3]))
        mod = d_lin > 1e-5 or d_ang > 1e-4 or abs(r.body_yaw - tr.body_yaw[k]) > 1e-9  # above the SO(3) re-projection noise
        flt.append(frame(tr.t[k], r.pose, r.body_yaw, tr.antennas[k], r.clearance_mm, mod))
    for kind, frames in (("requested", req), ("filtered", flt)):
        p = os.path.join(a.out, f"{name}.{kind}.json")
        with open(p, "w") as fh:
            json.dump(doc(name, tr.source, kind, frames), fh, separators=(",", ":"))
    n_mod = sum(fr["modified"] for fr in flt)
    line = (f"{name:18s} {tr.source:8s} hit={name in KNOWN_HITS!s:5s} frames {len(flt):5d} modified {n_mod:4d} "
            f"min clearance requested {min(fr['clearance_mm'] for fr in req):6.1f} filtered "
            f"{min(fr['clearance_mm'] for fr in flt):6.1f} mm; max deviation {m['dev_mm']['max']:4.1f} mm "
            f"{m['dev_deg']['max']:4.1f} deg; unreachable {m['unreachable']}, joint-clamped {m['limit_clamped']}, "
            f"fallback {m['classes']['fallback']}")
    print(line)
    summary.append(line)
with open(os.path.join(a.out, "summary.txt"), "w") as fh:
    fh.write(f"S0 prefiltered trajectories, margin {a.margin:g} mm, geometry {filt['geometry']} "
             f"({filt['geometry_hash'][:16]}...), code {filt['git']}\n" + "\n".join(summary) + "\n")
