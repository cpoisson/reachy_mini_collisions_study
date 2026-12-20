# Review of integration options for a head/shell filter

This document reviews a proposal for a lightweight head/shell filter in the conversation app. Most of the review is about how and where to integrate any filter: an app-side hook versus the daemon, refuse/hold versus projection, path checks between poses, simulation-only validation, app-only scope and distribution. The proposal's own check, the lowest head-hull vertex against a shell plane, is evaluated in the last section ("Plane filter evaluation").

## The proposal (summary)

- Precompute the convex hull of the head from the 3D model, reduced to about 32 vertices.
- In the body frame, represent the top of the shell by a conservative horizontal plane.
- On every command, rotate the hull vertices, take the height of the lowest one (about 32 dot products), and compare it with the plane.
- If clearance is insufficient, attenuate or refuse the command without sending a pose jump.
- If the plane blocks too many lateral gestures, refine the shell into a few convex volumes.
- First test: in the conversation app, hook the filter into `MovementManager._issue_control_command()` (`moves.py`), just before `set_target()` and after moves are combined. Replay a colliding animation in simulation, logging min clearance, refused poses and p99 compute time. Check the path between two poses, then validate the margin on the real robot at low speed.
- Scope: head/shell only.
- Distribution: a small Hugging Face Space app installable from Reachy Mini Control (daemon unchanged), with a with/without comparison in simulation only. If convincing, propose a daemon-side PR.

## Integration options reviewed

1. **App-side hook vs daemon-side offsets.** The daemon applies face tracking (`linear_pose_interpolation` towards the tracking aim) and speech wobble (`compose_world_offset`) *after* `set_target()`, inside `update_target_head_joints_from_ik`. A filter in `moves.py` never sees the final pose. In `experiments/01_envelopes/results/gestures.txt`, a worst-case wobble stack removes another 10–20 mm (an upper bound), and a face-tracking anchor of pitch +10° / yaw ±20° turns 9 of the 22 gestures into collisions. Only a check placed after the offsets and before IK covers this.
2. **Present overshoots target.** Measured present poses exceeded the commanded targets: fear1 roll 31.6° vs 27.6°, downcast1 pitch 32.7° vs 22.5°, dance2 roll 33.0° vs 30.0°, dying1 roll 33.5° vs 30.0°. A filter on targets therefore needs extra margin, or calibration against present poses. Our margins were validated on present poses.
3. **Refuse/hold vs projection.** The daemon already holds the previous joints when IK fails, which is the refuse/hold behaviour. Holding freezes the head at the last accepted pose and jumps when a far-away target becomes valid again. That is exactly the pose jump the proposal wants to avoid. Measured projection (`experiments/01_envelopes/results/project_simple.txt`): gradient sliding along the boundary never penetrated and stayed within a few mm / degrees of the request on most moves (2–8 mm / 3–6.5°; up to 22 mm / 19° on dying1). Bisection back toward the last safe pose also never penetrated, but stuck at up to 26 mm / 40° away. Prefer projection, with rate limiting on release.
4. **Per-tick path check.** At ~50 Hz, consecutive targets are close, but the free space is not convex: two safe end poses do not imply a safe segment. A cheap check is to subsample the segment, which costs a few times the 16 µs GJK. The alternative is to bound the per-tick displacement against the margin (see `docs/future_work.md`).
5. **Simulation fidelity.** The MuJoCo model shipped with reachy_mini (`descriptions/reachy_mini/mjcf/reachy_mini.xml`) *does* include shell/head collision. It uses the same 7 coarse shell pieces and 1 coarse head piece (`class="collision"`, `contype=1`). A sim "with/without" comparison therefore reproduces our mesh model, including its known errors: at least 3.5 mm optimistic on fear1 (a real hit the mesh model passes at a 3 mm margin) and about 5 mm conservative around the rest pose (`waiting`). It can validate the plumbing (logging, no jumps, p99 time), not the margin.
6. **Sim-only evidence vs real labels.** The 13 real labels are the only evidence about the real shell. Any margin claim must be checked against them and against new hand-guided contacts (`robot/record_limits.py`), then verified slowly on the robot (`robot/verify_slow.py`). Simulation cannot replace that.
7. **App distribution.**
   - An app hook protects only that app's own moves. Other apps, the dashboard, recorded-move endpoints, SDK scripts and the joint-space paths (`set_target_head_joint_positions`, `goto_joint_positions`) bypass it.
   - The apps venv and the daemon can run different SDK versions (observed: 1.16.0 in the apps venv vs 1.15.1 in the daemon). An app-side filter would rely on geometry and conventions from a version the daemon is not running.
8. **Gravity compensation for hand calibration.** `gravity_compensation` is only accepted when the daemon runs the Placo kinematics engine. With the default analytical engine it returns 409. The hand-guided margin calibration therefore needs a daemon restart with `--kinematics-engine Placo`, or torque off with the head supported.

## Recommended revised plan

1. Replace the plane with **GJK between the full head hull and the 7 convex shell pieces** (shipped meshes). Measured: 16 µs on the Mac (~180 µs estimated on the CM4, ~1 % of a tick), 0.05 % range lost, 12/13 real labels with a 5 mm margin.
2. Put it **in the daemon**, after tracking and wobble and before IK. Apply it also to the joint-space paths via forward kinematics. Use gradient projection with a short release ramp instead of refuse/hold. Log min clearance, projected poses and p99 time.
3. Prototype it first in logging-only mode in the daemon (or in a fork), not in an app. Use simulation only to test plumbing and smoothness.
4. Calibrate the margin per region with hand-guided contacts and the 13 labels. Today the mesh is about 5 mm conservative near the rest pose and at least 3.5 mm optimistic in head-up + roll. Then run slow verification at the boundary, and only then dynamic replays.
5. Add a segment check, or a per-tick displacement bound, before trusting interpolation between validated poses.
6. Upstream as a daemon PR with the data set and the evaluation scripts. An app-only demo is fine for showing the effect, but not as a protection layer.

## Plane filter evaluation

### How it was evaluated

The harness is the same one used for the other candidates (`experiments/01_envelopes/plane_eval.py`, `experiments/01_envelopes/fit_plane.py`, `envelope.HullFilter`):

- **Ground truth:** the coarse convex collision meshes (head: 1 convex piece; shell: a ring of 7 convex wall pieces) with a 5 mm margin.
- **Data sets:**
  - an independent random calibration set and test set (20k poses each);
  - 36,815 real-motion frames (all emotions and dances at 50 Hz);
  - the 13 moves played on the robot and labelled hit / no hit by an observer.
- **Calibration:** each candidate gets an offset δ calibrated on the calibration set for zero false-safe on the mesh. For the plane, δ is the plane height in the body frame. The best label-fitted offset is reported as well.
- **Head hull:** the coarse head mesh has 70 hull vertices. Greedy reduction to 32 vertices (keep adding the dropped vertex furthest outside the reduced hull) leaves a **simplification error of 7.0 mm**: 15.1 mm at 16 vertices, 4.2 mm at 48. The error is subtracted from the clearance so the reduced hull stays conservative. It is measured as distance to facet planes, a lower bound on the true Hausdorff distance.

### Results (margin 5 mm; robot cost = Mac × ~11, the measured robot/Mac ratio for numpy code)

| candidate | Mac median / p99 | robot est. | false-safe (motion) | range lost (motion) | false-safe / lost (random) | 13 real labels (mesh-calibrated) | best label-fitted |
|---|---:|---:|---:|---:|---:|---:|---:|
| **plane**, 32-vertex hull (plane at z = 131.6 mm) | 5.3 / 9.4 µs | ~60 µs | 0.00 % | **84.6 %** | 0.00 % / 93.8 % | 6/13 (flags every move) | 9/13 (plane at 99 mm) |
| plane, full 70-vertex hull | 5.4 / 7.8 µs | ~60 µs | 0.00 % | 80.7 % | 0.04 % / 92.1 % | 6/13 | 9/13 |
| hull vertices vs half-spaces of the 7 shell pieces (32 v) | 96 / 134 µs | ~1 ms | 0.00 % | 70.9 % | 0.02 % / 91.0 % | 6/13 | 11/13 |
| GJK, 32-vertex hull vs 7 shell pieces | 16 / 22 µs | ~170 µs | 0.00 % | 13.4 % | 0.00 % / 51.4 % | 8/13 | 12/13 |
| **GJK, full head hull vs 7 shell pieces** | 16 / 26 µs | ~180 µs | 0.00 % | **0.05 %** | 0.00 % / 0.71 % | **12/13** (only `waiting`) | 12/13 |
| reference: 6D table, multilinear | 38 / 54 µs | 294 µs measured | 0.00 % | 0.91 % | 0.01 % / 6.1 % | 12/13 | 12/13 |
| reference: Placo IK + collision | 265 µs | 3.64 ms measured | – | – | – | 10/13 (Placo primitives) | – |
| reference: analytical IK (paid today) | 3.1 µs | 39 µs measured | – | – | – | – | – |

Raw output is in `experiments/01_envelopes/results/plane_eval_m5.txt` and `experiments/01_envelopes/results/plane_eval_m5.json`.

#### Is the contact under the head (plane) or lateral, on the rim?

It is on the rim, laterally. Evidence from the mesh model at the worst frame of every labelled run, plus the geometry:

- At neutral pose, the lowest head-hull vertex is at z = 138 mm in the body frame. The tops of the 7 shell pieces range from 115 to 148 mm. **The bottom of the head already sits inside the rim ring, below the highest rim points.** A plane that is conservative everywhere must lie at or above the neutral head bottom, so it rejects almost everything.
- At the contact or closest point of all 6 hits:
  - the contact normal is **17–70° from vertical** (41–70° for 5 of the 6);
  - the head-side point is **5–33 mm above the head's lowest vertex**;
  - the shell-side point is 2–16 mm below the top of its rim piece, at a radius of 55–68 mm.

  The lowest vertex of the head is not the part that touches. The side of the head meets the inner rim wall.
- The real no-hit `waiting` (z −46 mm, pitch +31°) lowers the head bottom far below any rim height. A plane fitted to the labels still fails on it and on downcast1, relief1 and welcoming2, so it gets 9/13 at best.

The "plane under the head" hypothesis is rejected. The proposal's own refinement, "a few convex volumes for the shell", is what is required. The shipped coarse decomposition already is a ring of 7 convex wall pieces. Using it with GJK against the **full** head hull (not the 32-vertex reduction) reproduces the mesh model exactly, at about 16 µs on the Mac, which is the cheapest accurate option measured so far.

Testing only hull vertices against shell half-spaces is not enough. It cannot see a rim edge entering a head face between vertices, which is the typical lateral contact, so it needs a large offset and loses 71 % of real motion.

## Future work

See `docs/future_work.md` (two-rate safety tier / interpolation tier).
