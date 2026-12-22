# Stewart rods and motor horns

Offline study, reachy_mini 1.15.1. The robot was not moved. Until now the collision model covered only the head against the shell. This note adds the six Stewart rods and the six motor horns.

## What Pollen's package models

All the geometry here is Pollen's. It comes from `descriptions/reachy_mini/urdf/robot.urdf` and `assets/kinematics_data.json` in the reachy_mini package, and the meshes are Pollen's CAD exports.

- **Motors and horns.** Joints `stewart_1..6` sit on `body_down_3dprint` and turn the horn links `dc15_a01_horn_dummy[_i]`. Each horn link has three meshes: a hub disc 8 mm in radius, a 40 mm arm (`mp01062_stewart_arm_3`, 16 mm wide at the hub and 7 mm at the tip) and a ball 4.7 mm in radius at the tip. The arm length is `motor_arm_length` = 0.04 m.
- **Rods.** The links `stewart_link_rod[_i]` use the mesh `stewart_link_rod`: a 5 mm round shaft between two ball sockets. Each socket is a disc 6 mm in radius and about 4 mm thick, and the two ball centres are 85 mm apart (`rod_length` = 0.085 m).
- **Passive joints.** `passive_i_x/y/z` are the ball joint at the horn tip. Rods 1–5 close on the head at `closing_i_2`, and rod 6 holds the head through `passive_7`. These head points are exactly the `branch_position` values in `kinematics_data.json`. The roll of a rod about its own axis is free, so no model fixes the orientation of the socket discs.
- **Collision models.** `robot.urdf` lists the rod and horn meshes as collision geometry. `robot_simple_collision.urdf`, the file Placo's optional collision check loads, has no collision for them: it has only two cylinders and two boxes on the body and one cylinder on the head. In the MuJoCo model the rods and horns are visual only (`contype 0`).
- **Daemon.** The state API takes `with_passive_joints`, but it fills the field only with the Placo kinematics engine. On this robot (AnalyticalKinematics, the default) a GET returns `"passive_joints": null`. The rods are therefore computed from the head pose, not read from the daemon.

## Model

Each rod is a capsule from the horn ball to the head ball, with radius 2.5 mm, plus a 6 mm sphere at each ball for the sockets. The spheres are conservative because the discs can roll. The rod ends come from the head pose through the daemon's IK (`reachy_mini_rust_kinematics`), so every rod is 85 mm long to within 0.001 mm. Joint angles and poses in the logs are not sampled at the same moment and can disagree by several mm on fast moves, so the IK is used instead of the logged joints. Horns are computed with their exact meshes, because a horn's position depends only on its own motor angle. Distances to the shell, the head and the fixed parts use Pollen's visual meshes (`experiments/06_rods/rods_scene.py`). A legitimate joint is never counted: the 12 mm of each rod next to its own head ball is excluded, and so are pairs that share a joint or two head-end sockets (their centres are fixed 14 mm apart).

## Findings

All numbers come from `experiments/06_rods/results/stewart_rods.txt` (`experiments/06_rods/rods_eval.py`). Positive values agree with the convex `rim60` pieces within 0.2 mm. Negative values mean the parts overlap; their size depends on the model, because the shell wall is thin.

- **Horns never reach the shell.** They stay at least 4.9 mm away in every frame analysed, and about 5 mm at worst across the whole joint range. They never reach the head either: the head stays at least 36 mm above them.
- **Rods 3 and 4 (at the back) reach the back lip of the shell opening.** This happens when the head moves back, sideways or turns, while the head itself stays 14–30 mm from the shell. Just below the head, the rods pass within a few mm of the opening's inner edge (inner radius about 50–56 mm, z 120–132 mm).
  - Labelled runs (measured): curious1 −0.0 mm (no hit), downcast1 0.1 (no hit), dance2 −0.2 (hit) and dance3 −1.3 (hit), each with the head 15–27 mm away.
  - Library: 15 of 106 moves come within 1 mm, on 1,374 frames. On 1,326 of those frames the head is at least 8 mm from the shell. The worst are go_away1, calming1 and reprimand2, with overlaps down to −3.3 mm when the head moves back about 30 mm or pitches.
  - The head/shell filter (pollen-coarse, 8 mm) leaves 331 of these frames unchanged, in 9 moves.
- **Rods against each other** come no closer than 1.5 mm, and only between the horn-end sockets of neighbouring branches (1–6, 2–3, 4–5) in low, retracted poses (dying1, side_peekaboo, waiting, jackson_square). This uses the conservative sphere. Rods come no closer than 3.5 mm to the other horns, and 0.6 mm to the head (no_sad1).
- **Horn against its stop.** Pollen's URDF joint limits are the angles at which a horn touches the tricap (±80°) or a neighbouring motor. When a motor is within 3° of its limit, its horn is 0.0–0.3 mm from that part. The daemon's IK targets go up to 23° past these limits. The measured motors went up to 1.6° past them, on dance2 filtered. The filter clamps to the limits, which leaves no margin. A motor near its stop is not audible on its own: yes1 sits within 2.3° of a stop on 150 frames and is the quietest recording.

## Do the rods explain the contacts that remain with the filter on?

**headbanger_combo: no.** With the filter on, the rods stay at least 9.3 mm from the shell, rods come no closer than 4.5 mm to each other, and the head-end check reads 5.3 mm. The head itself reads 1.6 mm on rim60 (measured), although the run used pollen-coarse at 8 mm. Horn 4 comes within 2.4° of its stop. The head is the more likely source.

**dance2: possibly.** With the filter on, rod 3 overlaps the back lip by 0.2–0.4 mm on about 30 frames, while the head is 27 mm away and the filter does not touch those frames. At the loudest microphone event of the filtered run, the head is 29 mm from the shell, rod 3 is 1.6 mm from the lip and horn 1 is 1.6° past its limit.

**The others: no.** For irritated2, lonely1 and dying1, the IMU and microphone peaks fall on head/shell clearances of 0.1–4 mm, with the rods 3 mm or more away. The same back-lip graze happens on curious1, which is labelled no-hit. So a mesh-level graze is not proof of an audible contact: the real lip may differ by a millimetre, or the rod may slide past quietly.

## Optional Envelope component

`Envelope("rim60", rods=True)` adds rod-shell and rod-rod checks. It uses the IK of the pose and leaves out socket-socket pairs. The clearance is then the minimum over the head-shell and rod checks, and `Contact.pair` says which check is closest (`head-shell`, `rod-shell` or `rod-rod`). `rods=False` is the default and does not change anything. Use it with rim60 only. Pollen's coarse blocks bulge into the opening below the rim, so with them the rods read 8 mm into the shell even at the waiting pose.

Cost on the Mac (Python, library frames): the median check goes from 173 µs to 716 µs. At a 3 mm margin, the share of flagged library frames goes from 11.3 % to 18.5 % (2,673 more frames, almost all rod-shell). On the labelled runs, curious1 drops from 11.2 to −0.3 mm, downcast1 from 5.3 to 0.0 and proud3 from 8.6 to 0.9, and all three are no-hits. With the rods counted, verdicts at 3 mm fall from 12/13 to 9/13 correct. fear1 moves only from 2.7 to 2.4 mm, so the rods do not explain it either.

**Recommendation.** Keep the rods off by default and out of the hard margin for now. During S1, with torque off and the head supported, move the head back and sideways and check whether rods 3/4 touch the back lip, and at what pose. Keep a 2–3° joint margin from the URDF limits as a separate candidate rule, to keep the horns off the tricap. Neither change is in the filter yet.

## Filter v2 retest: the rods on the measured poses (2026-12-17, 22:40)

With Predictive clearance (v2) the rods still hit on dance2 and side_to_side_sway ([operator_session_2026-12-17.md](operator_session_2026-12-17.md)). The v2 runs and their originals were played at 1×. Their logs hold the commanded targets and the measured poses and joints, so the rods can be placed where the robot actually put them (`experiments/06_rods/rod_retest.py`, `experiments/06_rods/results/rod_retest.json`). Distances below are centre-line distances from the rod axis to the rim (the shaft radius is 2.5 mm).

| run | closest rod | where | measured | predicted by v2 | approach speed (measured) |
|---|---|---|---|---|---|
| dance2 original / v2 | rod 3 | back-left lip, on the crest (z 128 mm), mid-shaft (26 mm from the head ball) | 2.10 / 2.45 mm | 3.87 / 5.11 mm | 134 / 146 mm/s |
| side_to_side_sway original / v2 | rod 2 (rod 5 on the other side) | left lip, on the crest (z 104 mm), mid-shaft (38 mm from the head ball), head at y ≈ +43 mm | 3.09 / 3.31 | 3.65 / 4.97 | 122 / 109 |
| curious1 (no hit) | rod 3 | back-left lip, crest (z 130 mm) | 2.22 | 4.72 | 27 |
| downcast1, understanding2 (no hit) | rod 4 | back-right lip, crest | 2.82, 3.00 | 6.09, 7.04 | 20, 13 |

**The geometry was not the problem.**

- Every closest approach is on the crest of the lip (0 mm below it), not lower on the inner wall.
- The rim-lip test agrees with Pollen's visual mesh within 0.06 mm on these frames.
- Placing the rods from the measured motor angles instead of the IK of the measured pose changes nothing: the median closure error is 0.1–1.3 mm and the distances agree within 0.04 mm.
- The sockets play no part, since the contact is mid-shaft. The horns stay away.

**The tracking model was the problem.**

- **v2 moved the targets but not the head.** On dance2, v2 pulled the target 3 mm forward at the critical moment (x −21.5 → −18.4 mm), yet the measured peak moved only 0.4 mm (−20.0 → −19.6): the head overshot the flattened target.
- **The model under-predicts the strokes.** On side_to_side_sway the targets swing ±40 mm and the head reaches ±43, but the model (fitted on dying1 and headbanger_combo only) predicted ±38–40. Its rod predictions were therefore 0.6–4 mm optimistic.
- **Refitting helps.** Refitted on all 150 runs at 1× (`experiments/06_rods/results/overshoot_model_rods.json`, `experiments/06_rods/rod_recalibrate.py --refit`), the joint RMS error on the held-out retest runs drops from 2.1–2.9° to 1.5–2.1°, and the predicted strokes match: sway ±43 mm, dance2 x −22 mm.

**A distance threshold cannot separate the labels.** On measured poses curious1 comes closer (2.22 mm, no hit) than dance2 with v2 (2.45 mm, hit). The approach speed does separate them. Every labelled hit approaches the lip at 109–146 mm/s; every no-hit approaches at 29 mm/s or less. The labels are impacts. A slow graze, if it happens, is neither heard nor seen.

**New rod model.** A rod hits when its centre-line distance c < R + τ·v, where v is its approach speed toward the lip over the last 100 ms (counted only within 12 mm of the rim). Fitted for the largest label margin (`experiments/06_rods/results/rod_recalibration.txt`), the static term R comes out at 0: the criterion is a velocity damper, as G6 is for the head.

- On measured poses: R = 0.05 mm, τ = 27.5 ms, label margin 1.37 mm.
- On poses predicted with the refitted model (what the filter sees): R = 0, τ = 37.5 ms, label margin 0.29 mm.

Both reproduce the labels:

- hits: all 18 dance2 and side_to_side_sway runs (original, v1 and v2);
- clear: 30 runs of curious1, downcast1, amazed1, yes1, no1, cheerful1, welcoming2, laughing2, understanding2, thoughtful2, simple_nod, yeah_nod;
- clear in the library prediction: proud3.

The five runs of dance3 also read as rod hits; the operator reported "shell only" for them.

The filter applies 1.5× the calibrated τ (55 ms), with the requirement capped at 4.5 mm and a 0.25 mm margin. The extra τ costs nothing on slow approaches.

## Second retest: an approach-speed cap near the lip (2026-12-17, 23:25)

With the first speed criterion (c < 37.5 ms × v), the rods still touched: dance2 slightly, side_to_side_sway on both sides, and dance3 slightly at the back, where the head contact was gone. In the logs of that session (`experiments/06_rods/rod_recalibrate.py`, `experiments/06_rods/results/rod_recalibration.txt`):

| v2 run | measured: closest / speed there | predicted by v2: closest / speed there | largest predicted approach speed within 8 mm |
|---|---|---|---|
| dance2 (2 runs) | 2.62–2.69 mm / 95–117 mm/s | 3.02–3.03 / 30–38 | 108–110 mm/s |
| side_to_side_sway | 3.38 / 119 | 4.66 / 73 | 121 |
| dance3 | 3.17 / 48 | 2.46 / 28 | 90 |

The distances were predicted within −1.3 to +0.7 mm. At the closest point, though, the robot approached 1.6–3× faster than predicted. v2 had shaped the prediction to slow down only at the closest point, and the real head did not slow down there. Measured against predicted, the near-lip distances differ by down to −4 mm at the 5th percentile, so a static rod margin of 1.5–2 mm on predicted poses cannot be used: curious1 (no hit) reads 0.47 mm predicted. The lateral excursion of sway (±43 mm) is already predicted by the refitted model, so no extra y correction is needed.

**Rule now used:** an approach-speed cap. A rod hits when c < min(8 mm, 0.1 s × (v − 20 mm/s)), where v is its largest approach speed over the last 100 ms. Every labelled hit approaches at ≥ 90 mm/s (predicted, within 8 mm) and every no-hit at ≤ 29. On the predicted poses:

- all 20 rod-hit runs score −1.06 mm or worse;
- the 30 clear runs score +0.46 mm or better (curious1);
- dance3 v2 is now counted as a rod hit.

The filter applies 0.15 s × (v − 20 mm/s), capped at 8 mm, plus 0.3 mm. A rod may come close to the lip only slowly. Run through the same prediction, v2 now approaches the lip at ≤ 66–68 mm/s within 8 mm and ≤ 41–51 mm/s within 5 mm (the hits: ≥ 90). Its closest predicted distance is 7.8 mm on sway, 3.5 on dance2 and 3.0 on dance3.

## Third retest: the right side (2026-12-18)

side_to_side_sway still touched slightly at the rods on the robot's right side. On the measured joints, rod 5 reached 4.51–4.66 mm, while the filter had predicted 7.8 mm. Rod 2, on the left, reached 4.69–4.99 mm and did not touch. Unfiltered, rod 5 stops at 3.43–3.67 mm, against 3.10–3.20 for rod 2, so the right side touches about 0.4 mm earlier. The prediction is 3.3 mm optimistic on every rod of the filtered runs: the robot does not follow the short z/x correction v2 adds at each end of the stroke, and its lateral stroke stays at ±42–44 mm. Rod 5 now has its own approach-speed rule (`rod_vcap_mm_s` 0, `rod_tau_s` 0.25 s). The analysis, the margins left and why the back rods 3/4 are unchanged are in [filter_v2.md](filter_v2.md) ("Third update"), and the per-run numbers in `experiments/03_lag_tracking/results/prediction_gap.txt` (`experiments/03_lag_tracking/prediction_gap.py`).

## The tracking model behind the gap (#42)

The 3.3 mm was the per-motor lag model, not the rods. The six servos drive one rigid head, and a lateral sway is the slowest and least damped mode of that head. The robot keeps its lateral momentum through v2's short z/x correction, which a model with one lag per motor cannot reproduce. The rod channel now uses the coupled model of `experiments/03_lag_tracking/results/tracking_model.json` (`experiments/03_lag_tracking/tracking_model.py`), the same as the head channel. On the latest v2 sway runs it predicts rod 2 at 5.3–6.0 mm against 4.6–5.0 measured (before: 7.6–8.2), and rod 5 at 5.9–7.0 against 4.5–5.1 (before: 7.8–8.8). The unfiltered runs read below their contact level. Rod 5 is still the most optimistic, so its own rule stays. Held out by move, the filtered runs that touched read −0.47 mm at the rods' p5 (before +0.08), and the rule (0.15 s × (v − 20 mm/s), capped at 8 mm, + 0.3 mm) is unchanged. With the new prediction, v2 cuts the sway's lateral amplitude from 0.88 to 0.83 of the original and holds 23 ticks. The native port keeps the per-motor model until #44. Details: [filter_v2.md](filter_v2.md), "Fourth update".

## Manual rod check (2 minutes)

The goal is to check where the rods really touch with the head still. The model says: rod 2 on the left lip at head y ≈ +43 mm, rod 5 on the right lip at y ≈ −43 mm, and rod 3 on the back-left lip at head x ≈ −20, y ≈ +13 mm.

1. **Safe mode.** Stop every app and leave the live UI idle. Hold the head with one hand, then run `python robot/record_limits.py record --host <robot-ip> --out data/rod_check.jsonl --allow-disabled`. This turns the torque off (gravity compensation needs Placo), records the pose and joints at 20 Hz, and sends no motion. Keep supporting the head: it sinks without torque.
2. **Left and right.** Keep the head level at its normal height and slide it slowly to its left, along +y, until a rod touches the lip, or until the head stops. At the first touch, press `c`; press `n` about 2 mm before it. Do the same to the right.
3. **Back.** Move the head straight back, then back-left and back-right, and tag the same way.
4. **What to look at for each direction:**
   - does a rod touch before the head shell does?
   - which rod: left or right side, front or back of the pair;
   - where: the top edge of the lip, or the inner wall below it (how far down);
   - roughly how far the head has moved;
   - whether pressing a little harder makes a sound.
5. **Finish.** Press `q`. Bring the head back to neutral by hand. Re-enable torque from the dashboard with the head supported at neutral.
6. **Report back:** the answers to step 4 for each direction, plus `data/rod_check.jsonl`. The rod clearance at each tagged sample then shows the static error of the model at the lip (R) separately from the speed effect (τ).

## Reproduce

```sh
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rods_eval.py      # about 8 min on 10 cores; writes experiments/06_rods/results/stewart_rods.{json,txt}
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rod_retest.py     # the v2 retest on measured poses: experiments/06_rods/results/rod_retest.json
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rod_recalibrate.py --refit   # refit + speed criterion: experiments/06_rods/results/rod_recalibration.txt
PYTHONPATH=. python -m pytest tests/test_rods.py
```
