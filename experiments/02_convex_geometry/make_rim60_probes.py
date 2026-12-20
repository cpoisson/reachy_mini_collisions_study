"""Write reachy_collision/data/rim60_reference.json: the source-mesh hashes and 400 probe poses with their
clearance on the study's reference rim60 pieces (assets/meshes/shell_rim_60). The package uses them to verify a
rim60 build made on the user's machine (reachy_collision.build_geometry). Poses only, no geometry.

  PYTHONPATH=. python experiments/02_convex_geometry/make_rim60_probes.py
"""
import json
import math

import numpy as np

from reachy_collision.build_geometry import probe_clearances, source_hashes, study_dir
from reachy_collision.frames import pose_from_xyzrpy
from reachy_collision.kinematics import JOINT_LIMITS, Kinematics

rng = np.random.default_rng(20261218)
kin = Kinematics(automatic_body_yaw=False)
cand = []
while len(cand) < 4000:
    q = [rng.uniform(-0.025, 0.025), rng.uniform(-0.025, 0.025), rng.uniform(-0.05, 0.01),
         math.radians(rng.uniform(-35, 35)), math.radians(rng.uniform(-35, 35)), math.radians(rng.uniform(-60, 60))]
    j = kin.ik(pose_from_xyzrpy(*q), 0.0)
    if np.all(np.isfinite(j)) and np.all(j >= JOINT_LIMITS[:, 0]) and np.all(j <= JOINT_LIMITS[:, 1]):
        cand.append(q)
probes = [{"pose": [round(float(v), 7) for v in q]} for q in cand]
c = probe_clearances(study_dir(), probes)
keep = [i for i in np.argsort(np.abs(c - 3.0)) if -8 <= c[i] <= 15][:400]
out = {"description": "Probe poses (body frame: x, y, z [m], roll, pitch, yaw [rad]) and their clearance [mm] on "
                      "the study's reference rim60 pieces + exact head hull; SHA-256 of the reachy_mini source meshes.",
       "sources": source_hashes(),
       "probes": [{"pose": probes[i]["pose"], "clearance_mm": round(float(c[i]), 4)} for i in sorted(keep)]}
json.dump(out, open("reachy_collision/data/rim60_reference.json", "w"), indent=0)
cc = np.array([p["clearance_mm"] for p in out["probes"]])
print(len(cc), "probes; clearance min/median/max", cc.min(), np.median(cc), cc.max())
