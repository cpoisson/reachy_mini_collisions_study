# 01 Envelopes: is there a cheap check that keeps the head off the shell?

**Question.** Which per-tick check keeps the head off the shell within the CM4's budget: a precomputed table, a
capsule-and-spheres proxy, a tilt cone, a plane under the head, Placo's self-collision, or an exact distance (GJK)
between convex pieces? Each is measured against the mesh ground truth (all emotions and dances at 50 Hz) and the 13
moves labelled hit or no hit on the robot.

**Conclusion.** No low-dimensional envelope holds: contact is lateral, on the rim, and depends on tilt, x/y shift and
yaw together. The 4D table loses 68.9 % of real motion, the plane filter 84.6 % (6/13 labels), the tilt cone gets
8/13. GJK between the full head hull and Pollen's 7 convex shell pieces costs 16 µs on the Mac (about 1 % of a CM4
tick, estimated), loses 0.05 % and gets 12/13 at 5 mm. Decision record:
[DR-0001](../../docs/decisions/0001-gjk-on-convex-pieces.md); details in the [README](../../README.md#results) and the
[plane-filter evaluation](../../docs/review_integration_options.md#plane-filter-evaluation).

| | |
|---|---|
| Needs | recorded data only (the 13 labelled runs of 2026-12-16), except `robot_bench.sh` (CPU bench over ssh on the robot, no motion) |
| Inputs in git | `data/played_2026-12-16/` (13 labelled runs), the `reachy_mini` 1.15.1 meshes and URDF, the emotions dataset (pinned revision, downloaded from Hugging Face) and the dances library |
| Inputs not in git | the tables `results/table_*.npz` (33 MB each for the 6D ones) and `results/trajectories.npz`: generated, rebuilt by `build_all.sh` and `trajectories.py` |
| Runtime (Mac M2 Pro) | tables about 10 min on 10 cores (`build_all.sh`, log in `results/build_all.log`); every other script 2–30 s |
| Outputs | `results/`: see the table below. `results/LICENSE.md`: the proxy and plane files are Pollen-derived (CC BY-NC-SA) |

## Reproduce

From the repository root, in the locked environment (see [experiments/README.md](../README.md)):

```sh
python experiments/01_envelopes/check_model.py      # frame conventions; primitive clearance == pinocchio; Rust IK == Placo IK
python experiments/01_envelopes/trajectories.py     # emotions + dances -> results/trajectories.npz (not in git)
experiments/01_envelopes/build_all.sh               # the tables -> results/table_*.npz (not in git), ~10 min
python experiments/01_envelopes/sensitivity.py
python experiments/01_envelopes/fit_proxy.py --model simple && python experiments/01_envelopes/fit_proxy.py --model mesh
python experiments/01_envelopes/evaluate.py --model mesh --margin 5 --only x-y-z \
  --table experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-20-2.5-2.5-2.5-10.npz \
  > experiments/01_envelopes/results/evaluate_mesh_m5.txt
python experiments/01_envelopes/real_eval.py --margin 3 --mesh-delta 0.34 > experiments/01_envelopes/results/real_eval_m3.txt
python experiments/01_envelopes/real_eval.py --margin 5 --mesh-delta 0.34 > experiments/01_envelopes/results/real_eval_m5.txt
python experiments/01_envelopes/gestures_eval.py > experiments/01_envelopes/results/gestures.txt
python experiments/01_envelopes/tilt_cone.py > experiments/01_envelopes/results/tilt_cone.txt
python experiments/01_envelopes/project_eval.py > experiments/01_envelopes/results/project_simple.txt
python experiments/01_envelopes/tilt_cone_v2.py
python experiments/01_envelopes/fit_plane.py --n 32 && python experiments/01_envelopes/fit_plane.py --n 70
python experiments/01_envelopes/plane_eval.py --margin 5 > experiments/01_envelopes/results/plane_eval_m5.txt
OMP_NUM_THREADS=1 python experiments/01_envelopes/bench.py --json experiments/01_envelopes/results/bench_mac.json
experiments/01_envelopes/robot_bench.sh             # optional, on the robot: throwaway venv in /tmp, cleaned afterwards
```

Check against the committed results: `python -m experiments.reproduce 01`.

## Scripts and outputs

| script | output in `results/` | what |
|---|---|---|
| `../shared/common.py`, `../shared/motions.py` | – | ground truth (coal distance on Placo's primitives or Pollen's coarse meshes), Rust IK reachability, pose conventions, motion loaders; shared with 02, 08 and `robot/` |
| `envelope.py` | – | the runtime candidates: table, proxy, hull/plane filter, projection |
| `check_model.py` | – (prints) | frame conventions and IK cross-checks |
| `trajectories.py` | `trajectories.npz` (not in git) | every emotion and dance at 50 Hz with its ground truth |
| `build_table.py`, `build_all.sh` | `table_*.npz` (not in git), `build_all.log` | 4D, 5D and 6D clearance tables |
| `sensitivity.py` | `sensitivity.json` | clearance sensitivity per axis near the envelope |
| `fit_proxy.py` | `proxy_simple.npz`, `proxy_mesh.npz` | capsule + spheres proxy |
| `evaluate.py` | `accuracy_mesh_m5_x-y-z.json`, `suspects_mesh_m5_x-y-z.json`, `evaluate_mesh_m5.txt`, `accuracy_simple_m3_x-y-z.json` | false-safe / false-unsafe of each candidate |
| `real_eval.py` | `real_eval_m{3,5}.{json,txt}` | the 13 labelled runs |
| `gestures_eval.py` | `gestures.{json,txt}` | speech gestures of the conversation app |
| `tilt_cone.py`, `tilt_cone_v2.py` | `tilt_cone.{npz,txt}`, `tilt_cone_v2.{json,txt}` | pure tilt cone, then closed-form cones with x, y, yaw terms |
| `project_eval.py` | `project_simple.txt` | projection quality of the per-tick filter on the table |
| `fit_plane.py`, `plane_eval.py` | `plane_head{32,70}.npz`, `plane_eval_m5.{json,txt}` | plane filter and GJK on reduced head hulls |
| `bench.py`, `robot_bench.sh` | `bench_mac.json`, `bench_robot.json` | cost per call on the Mac and on the CM4 |

`accuracy_mesh.json`, `accuracy_simple.json`, `suspects_mesh.json`, `suspects_simple.json`, `evaluate_mesh.txt` and
`evaluate_simple.txt` come from an earlier version of `evaluate.py` (file names without the margin, mesh delta 0.59)
and are kept as they were; the current script writes the `_m<margin>_<dims>` files instead.
