# Predictive clearance

Predictive clearance (v2 in code and experiment records) uses a tracking model to check where the head and
rods are expected to move, not just the poses they are commanded to reach. It is the live UI's default filter.
It has two modes: **whole move known** ("full" in code and records), with look-ahead, and **live** ("causal"),
one tick at a time with no future input.
**Target clearance** (v1) checks commanded poses against pollen-coarse at 8 mm.
**Whole-move optimisation** is a separate offline method that edits the entire clip for head clearance.

Study setup: reachy_mini 1.15.1, one robot and one shell. Offline evaluations and operator retests are identified below.

The labels come from the operator's before/after session at 1× ([operator_session_2026-12-17.md](operator_session_2026-12-17.md),
`data/labels_operator_2026-12-17.jsonl`). v1 still touched in four places:

- **Stewart rods:** side_to_side_sway hits with its rods on both sides. dance2 filtered hits mostly with a rod.
- **Front-right cheek:** helpful1 ("clack"), lonely1 and irritated2 (light). In this region the tops of Pollen's coarse collision blocks sit up to 25 mm below the crest of the visual shell.
- **Back of the head:** fear1 still hits hard and headbanger_combo gives a small clack. This comes from lag and overshoot.
- **Retract poses:** waiting and mini-deep-sleep were held up and rose when they should stay down.

v1 also cost y amplitude on dying1 and side_peekaboo.

Code: `reachy_collision/filter_v2.py` (filter), `reachy_collision/rod_lip.py` (rod test),
`reachy_collision/rod_shell.py` (capsule reference), `experiments/05_filter_v2/v2_eval.py`, `experiments/06_rods/rod_lip_eval.py`,
`experiments/05_filter_v2/v2_calibrate.py`. The tunable parameters live in `reachy_collision/filter_v2_config.json`, shared with
the native port. These are the head bias per region, the rod rule per rod, the lag models and the release
floor; tuning needs no rebuild. The live UI precomputes v2 in Python at startup, v2 first. A native port in Rust
has both modes: whole move known (full), with the same output, and live (causal), for the daemon hook (see "Native port" below).

```sh
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_eval.py --labelled --library   # experiments/05_filter_v2/results/filter_v2_eval{.txt,_all.json}, 2.5 min on 10 cores
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_eval.py --calibrate             # predicted minimum per region of the v1 runs
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rod_lip_eval.py                    # experiments/06_rods/results/rod_lip_eval.{txt,json}
PYTHONPATH=. HF_HUB_OFFLINE=1 python -m pytest tests/test_filter_v2.py tests/test_live_ui.py
```

## What it does

Per tick at 50 Hz, with the request known 140 ms ahead (`reachy_collision/filter_v2.py` has the details):

1. **Geometry.** The head and shell use rim60 + the exact head hull, through native parry queries when available. The rods use the rim-lip test below.
2. **Prediction.** The tracking model of `experiments/03_lag_tracking/results/tracking_model.json` gives the pose the robot will actually reach: the six servos and the rigid head they drive, coupled through the Stewart Jacobian, with one dead time and the static Stewart offset, followed by FK (#42; before, a per-motor lag, `experiments/03_lag_tracking/results/overshoot_model*.json`, which the native port still uses). The **gate** accepts a candidate target only if three conditions hold:
   - its own clearance is at least 3 mm, segment included;
   - the predicted measured poses at every tick of the next 140 ms keep the margins, with the outputs already sent, then the candidate, then the candidate held; the head poses are also checked every 60 ms up to 320 ms (`tail_s`, `tail_step_s`), where the fitted step responses peak, and at steady state;
   - the steady state of the candidate held keeps them too.

   Because the gate checks the candidate held, holding the last output always remains acceptable.
3. **Look-ahead shaping.** A correction is computed for every request frame:
   - on its target;
   - on the predicted measured pose of the shaped sequence, applied 2 ticks earlier, in 3 rounds.

   Each correction is spread over the 140 ms before and after the frame, so the output starts to deviate before the request becomes unsafe and rejoins it smoothly. The head part of that envelope is then widened by `shape_smooth_ticks` (2) on each side and averaged over the same window, so corrections of different sizes on successive frames no longer make the plan chatter (Python only, see "Third update" below). If the gate refuses a candidate, the filter tries in order:
   - a projection onto the gate's own constraint, so the output slides along the boundary;
   - a bisection from the last output;
   - holding the last output.
4. **Margins.**
   - **Head-shell:** 3 mm on targets. On predicted poses, per region, a static term plus a term that grows with the head's approach speed, plus 0.3 mm (#42, "Fourth update" below; the native port keeps the #30 regional bias: 3 mm plus the predicted minimum of the labelled v1 runs that touched in that region).
   - **Rods:** the effective radius is calibrated on predicted poses (4.4 mm), and a 0.15 mm margin is added for the lip model.

   When the head is pinched between two walls, every piece within the bias spread is checked, because the witness returned by a single query is arbitrary.
5. **Expressiveness.** Corrections use a weighted projection that costs y 4× and head yaw 10× more than x, z, roll and pitch. An axis pushed further from neutral than the request costs 10× more, so the filter reduces motion and never exaggerates it. In practice it removes contact with z, roll and pitch and keeps y. When the rods are the constraint, the correction is driven by the rod gradient alone, so the rods are a second step applied only when violated, under the same gate and speed rules.
6. **Retract poses (G6).** waiting, mini-deep-sleep, toc-toc-toc and sleep are on the allowlist. They are never held up and follow the request with two limits:
   - below 5 mm, the approach speed toward the shell is at most 4/s times the clearance left to the request's own clearance, but never less than 3 mm/s;
   - within 2 mm of the shell, the closest head point moves tangentially at most 10 mm/s.
7. **Speed and reach.** Each step is at most 1.2× the request's peak step, with a floor of 25 mm/s and 30°/s, in both the body frame and the world frame. When the IK has no solution, the head keeps its last reachable body-frame pose while the body yaw follows, so the output no longer jumps when the request becomes reachable again.

## Calibration

**Head bias by region.** The bias is the predicted minimum clearance of the v1 runs labelled as touching in that region (`experiments/05_filter_v2/v2_eval.py --calibrate`). Azimuth is measured in the body frame, with 0° at the front and 90° to the left. Each region is a 45° sector, blended into its neighbours over ±7.5°.

| region | bias | from |
|---|---|---|
| front | 2.6 mm | dying1 |
| front-left | 6.5 (4.9 until #30) | dance3 (v1 runs; raised after the dance3 v2 retest, see below) |
| left, right | 3.0 | (no labelled contact; front-right value) |
| back-left | 6.7 | fear1 |
| back, back-right | 5.6 | headbanger_combo |
| front-right | 3.0 | dance3, lonely1 2.4, helpful1 1.1, irritated2 0.0 |

The predicted minimum of a labelled contact sits up to 6.7 mm above zero. Even the measured pose of fear1 reads +2.7 mm. The model is optimistic exactly where the contacts happened.

**Rods, update after the robot retest (2026-12-17, 22:40).** With v2, the rods still hit on dance2 and side_to_side_sway. The 4.4 mm radius below failed for two reasons:

- the tracking model predicted the rod positions 0.6–4 mm too optimistically;
- a pure distance threshold cannot separate the labels on measured poses: curious1 comes closer than dance2 does under v2, but slowly.

The rod channel now uses a tracking model refitted on all 150 runs at 1× (`experiments/06_rods/results/overshoot_model_rods.json`). Its criterion depends on the approach speed: a rod hits when its centre-line distance c < τ·v (τ = 37.5 ms calibrated, R = 0). The filter applies 55 ms, caps the requirement at 4.5 mm and adds a 0.25 mm margin. The head channel is unchanged. The details are in [stewart_rods.md](stewart_rods.md#filter-v2-retest-the-rods-on-the-measured-poses-2026-12-17-2240), and the evaluation table below uses this model. The rest of this section is the first calibration, kept for the record.

**Second update (23:25 retest).** The rods still touched slightly (dance2, dance3) or on both sides (side_to_side_sway). The robot approached the lip 1.6–3× faster than predicted at the closest point. The rod rule is now an approach-speed cap: need c ≥ min(8 mm, 0.15 s × (v − 20 mm/s)) + 0.3 mm (calibrated contact: 0.1 s, all 20 hit runs and 30 clear runs separated; [stewart_rods.md](stewart_rods.md#second-retest-an-approach-speed-cap-near-the-lip-2026-12-17-2325)). The cost is side_to_side_sway y amplitude 0.89 (velocity correlation 0.99, 72 % of ticks modified, ≤ 16.5 mm), dance2 1.00 / 0.94, dance3 1.00 / 0.85, dying1 0.89 / 0.66, side_peekaboo 1.00 / 0.85. The typical moves are unchanged; enthusiastic1 and neck_recoil now change on 4–5 ticks (≤ 1.7 mm).

**Third update (2026-12-18 retest, #30).** The operator still saw a slight touch at the rods on the robot's right side (side_to_side_sway), a lost bit of fluidity and expressiveness on side_peekaboo, and, from the 2026-12-17 session, a very light touch of the back rods on dance2 and of the left cheek on dance3. `experiments/03_lag_tracking/prediction_gap.py` (`experiments/03_lag_tracking/results/prediction_gap.txt`) compares every logged run of these moves, measured against predicted:

- **The prediction is optimistic on the filtered outputs, not on the originals.** On side_to_side_sway, the unfiltered runs are predicted at or below the measured rods (by up to 1.5 mm). Their measured minimum is the contact level, so they cannot read lower. The three latest v2 runs read 4.51–4.99 mm measured against 7.8–8.4 predicted, about 3.3 mm optimistic on rods 2, 3, 4 and 5 alike. The robot reaches the unfiltered lateral stroke (y −41.6 to −42.4 mm and +43.1 to +44.6 mm) although v2 commands ±35.7 mm. The predicted stroke is ±38.5 mm. The v2 correction there is a 0.25 s bump (z +10 to +12 mm, x +4 to +8 mm, roll up to 3.5°) that the robot follows at about 40 % in z. A lag model fitted on these three runs alone reproduces them (rod 5: 4.84 against 4.51 mm measured), but it predicts dance2 and dance3 badly: the tracking error depends on the move, which one linear lag model cannot capture. The same gap shows on the head channel: dance3 v2 reads −0.3 to +0.6 mm in front-left measured against 8.0–8.1 predicted by the head lag model (3.2 with the rod lag model), and dance2 v2 reads −0.1 to +0.8 against 8.4.
- **Right against left.** The right side is the limiting one by about 0.4 mm. Unfiltered, rod 5 bottoms out at 3.43–3.67 mm against 3.10–3.20 for rod 2. Under v2, rod 5 touched at 4.51–4.66 mm, while rod 2 did not touch at 4.69–4.99 mm. These logs cannot tell whether that 0.4 mm comes from the shell, from rod 5's geometry or from a static offset of the model, so it is handled as a per-rod term.
- **side_peekaboo.** The head goes down 40 mm, then peeks sideways with ±20° of pitch. v2 keeps the full y (1.00) but stops the descent about 15 mm short (z range 0.67, pitch 0.68). The binding regions are front-left (azimuth 45–58°) and back (185–208°), with the 4.9 and 5.6 mm biases calibrated on fast hits (dance3, headbanger_combo). Measured, v2 stays 5.7 mm (front-left) and 8.0 mm (back) away, against 5.9 and 6.5 mm for v1, which did not touch. The plan also chattered: the per-axis maximum of corrections of different sizes on successive frames made 771 velocity sign changes against 63 in the request (z: 143 against 23), so the gate projected 167 ticks. There were no holds or bisections. On the robot, the chatter is smoothed by the motors. What shows is a sudden stop at the bottom of each descent and a plateau of about 0.45 s.

Changes, in `filter_v2_config.json`:

- **Rod 5:** `rod_vcap_mm_s` 0 and `rod_tau_s` 0.25 s (the others: 20 mm/s, 0.15 s). Near the right lip, rod 5 must approach at most 4 mm/s per mm of centre-line distance, and the requirement still caps at 8 mm. The rule binds only on side_to_side_sway and jackson_square (library: 3 moves change).
- **Front-left head bias:** 4.9 → 6.5 mm. The calibration rule (the predicted minimum of the run that touched) would give 8.1, and the robot follows those corrections poorly. Predicted with the rod lag model as a proxy of the robot, 6.5 mm moves dance3's front-left minimum by +1.9 mm.
- **`shape_smooth_ticks` 2** (above). It is Python only: `reachy_collision._native.v2_config_dict` drops the key. The native full mode therefore differs from Python on moves with head corrections until it is ported. The parity figures below predate this change.
- **Rods 3/4 (dance2): no change.** Every rule that moves dance2's rods away costs too much elsewhere. A static term (`rod_static_mm` ≥ 0.5 on rod 4) holds go_away1 (220 held ticks) and calming1 (velocity correlation 0.24 → 0.07), whose back rods start inside the band. A faster speed rule on rods 3/4 exaggerates dance2's pitch range (1.35–1.8×) and lowers its velocity correlation from 0.94 to 0.83–0.89. The last dance2 runs measured rod 3 at 3.05 mm (contact level 2.0–2.1) and rod 4 at 2.96–3.13 (contact level 2.4–2.55), so the margin left is 0.4–1.0 mm.

| move | before → after (#30) | margin left (estimated, measured) |
|---|---|---|
| side_to_side_sway | y amplitude 0.89 → 0.88, velocity correlation 0.99 → 0.98, modified 72 → 76 % | rod 5 +0.8 mm on the proxy (5.0 → 5.8; the proxy read 0.3 mm above the measured 4.51). Estimated 5.3–5.5 mm measured, about 0.7–0.9 mm above the right-side touch; rod 2 unchanged (4.69–4.99, no touch) |
| dance3 | velocity correlation 0.85 → 0.89, modified 24 → 28 %, y 1.00 | front-left +1.9 mm on the proxy; measured estimated +1.5 to +2.2 mm against −0.3 (touch) and +0.6 (no touch) |
| side_peekaboo | velocity correlation 0.85 → 0.86, modified 62 → 67 %, y 1.00, z 0.67 → 0.65, pitch 0.68 → 0.62, velocity sign changes 771 → 426, projected ticks 167 → 109 | head proxy front-left 6.0, back 6.9 (measured v2: 5.7, 8.0) |
| dance2 | velocity correlation 0.94, modified 33 → 37 % | rods unchanged: 0.4–1.0 mm (above) |
| dying1 | velocity correlation 0.66 → 0.73, y 0.89 → 0.85 | rod criterion +0.7 → +0.5 mm predicted |

Library (107 moves): no predicted head contact outside the retract poses and no predicted rod contact, before or after. Modified ticks go from 19.7 to 22.2 %, and the mean velocity correlation of the modified moves from 0.87 to 0.88. The 12 unchanged moves stay at 0 modified ticks, except downcast1: its front-left clearance sits just under the new margin, so 6 → 19 % of its ticks change, by up to 1.5 mm and 2.5°. The 3 extra predicted contacts on the originals (32 → 35) come from the higher front-left level, which the contact check uses.

The lasting fix is in the tracking model, not in the margins. Two options: a head channel on a lag model refitted on all runs, with the regional biases recalibrated; and a speed-aware head margin, like the rods have. side_peekaboo descends slowly and stays 5.7 mm away in front-left, while dance3 sweeps fast and touches. A static margin per region cannot separate them, so peekaboo pays for dance3. Both are done in the fourth update.

**Fourth update: a coupled tracking model and a head margin from the approach speed (#42).** Offline, from the logs of 2026-12-17/18; the robot was not moved. Python only: the native port keeps the #30 models and biases until #44, so **native and Python v2 now differ**.

*Why the lag model missed the filtered moves.* The per-motor model gives each motor its own dead time and second-order lag. On the v2 sway it predicts the rods 3 mm too far from the lip, and no training set or per-motor nonlinearity fixes that:

- **Training set.** Refitting on all 198 runs at 1× (originals, v1, v2, optimised) changes nothing, held out by move: sway v2 is still +2.2 mm on the rods. Within the sway alone, a per-motor fit on the originals predicts v2 1.5 mm optimistic; a fit on v2 alone reads the originals 1.5 mm pessimistic. No single per-motor model fits both commands of the same move.
- **Nonlinearity per motor.** Saturation of the acceleration, the velocity or the position error, a dead band and an error-dependent stiffness all leave the held-out joint error unchanged; the fitted limits never bind. Coulomb friction moves the sway rods by 0.5 mm only.
- **Coupling.** The six servos push one rigid head. Subtracting the original run from the v2 run of the same sway isolates the response to v2's correction. The robot follows only 38 % of its x and 52 % of its z, and none of its y reduction: the head keeps its lateral momentum. That is a property of the platform's modes, not of any single motor. Fitted per move, the motors' natural frequency ranges from 13 rad/s (sway, pure lateral) to 37, which one set of per-motor constants cannot hold.

One real nonlinearity matters for the logs: some originals ask for joints beyond their limits (curious1 asks stewart_4 for −95°, and the motor stops at −80°). Targets are now saturated at the joint limits before any prediction. This removes a 15 mm error at curious1's back.

*The model* (`experiments/03_lag_tracking/tracking_model.py`, `experiments/03_lag_tracking/results/tracking_model.json`, both channels). One rigid head on six position servos, linearised at the neutral pose through the Stewart Jacobian J:

    (J^-T M J^-1 + Ir) q'' = (q_target(t - d) - q) - kd q' - b (J^-T M J^-1 + Ir) q'

Here M is the head's mass and inertias (centre of mass h above the head centre), Ir is the motors' reflected inertia, and d is one dead time for all six motors (28 ms): 9 parameters, against 21 for the per-motor model. The static offset q += K q + b0 is fitted as before. The modes are 10.3, 12.2, 14.3, 17.2, 19.6 and 25.2 rad/s, and the lateral ones are the slowest. The model is linear, so the filter uses its 6×6 step-response matrix (`coupled_step_response`); body yaw keeps its per-motor lag. The file also carries a per-motor refit on the same runs (`joints`, `static`) for the trajectory optimiser.

*Validation* (`experiments/03_lag_tracking/results/tracking_model_cv.{txt,json}`): 198 runs, 26 moves. Every run of a held-out move is left out of its fit (5 folds of whole moves). The table reads predicted − measured in mm (> 0: the model is optimistic): the mean over runs (mean |·| in brackets) of the difference of the p5 and of the median of the head clearance and of the closest rod's lip distance. The runs that touched are scored apart ("touched"): their measured value is the contact level, so the prediction must not read higher. Only 18 originals touched nothing, and these come nowhere near the shell.

| model | original, no contact: head p5 / p50, rod p5 / p50 | filtered, no contact | filtered that touched |
|---|---|---|---|
| #30 head channel (fitted on dying1, headbanger_combo) | +0.25 (1.47) / +0.42, +2.64 (2.70) / +1.99 | +1.16 (1.63) / +0.78, +1.74 (2.05) / +0.74 | **+2.34** (2.38) / +0.88, +1.72 (2.01) / +0.87 |
| #30 rod channel (fitted on most of these runs) | −1.80 (2.54) / +0.23, +0.64 (1.45) / +0.37 | −0.33 (1.84) / +0.40, +0.17 (1.42) / −0.31 | +1.01 (1.66) / +0.67, +0.08 (1.19) / −0.22 |
| per motor, held out by move | −2.12 (2.84) / +0.11, +0.59 (1.55) / +0.44 | −0.75 (1.91) / +0.20, +0.08 (1.60) / −0.34 | +0.29 (1.50) / +0.50, +0.10 (1.24) / −0.26 |
| coupled, held out by move | −1.56 (2.60) / +0.33, −0.03 (1.77) / +0.26 | −0.67 (2.01) / +0.37, −0.64 (2.18) / −0.01 | −0.39 (2.35) / +0.36, −0.41 (1.52) / −0.20 |
| coupled, all runs (used) | −1.64 (2.42) / +0.36, +0.13 (1.88) / +0.39 | −0.87 (1.95) / +0.43, −0.71 (2.11) / −0.06 | **+0.33** (1.70) / +0.56, −0.47 (1.37) / −0.13 |

On the runs that matter, the filtered ones that still touched, the head moves from +2.34 mm optimistic (#30 head channel) to +0.33, and the rods from +0.08 to −0.47. Original and filtered are now off in the same direction (both slightly pessimistic at p5); before, the filtered ones were the optimistic ones. In aggregate the coupled model is no tighter than a per-motor refit: its scatter on the rods far from the lip is larger (headbanger_combo −5.6 mm, simple_nod −7, both 15 mm from the lip). Its gain is where the per-motor model failed (`experiments/03_lag_tracking/results/prediction_gap.txt`, closest approach, measured / #30 / coupled):

| run (v2) | rod 2 (left) | rod 5 (right, touched) | head |
|---|---|---|---|
| side_to_side_sway 151737, 152019, 152239 | 4.61–4.69 / 7.64–7.74 / 5.29–5.56 | 5.01–5.05 / 8.77–8.84 / 6.89–7.04 | — |
| side_to_side_sway 130253, 130540 | 4.74–4.99 / 7.85–8.22 / 5.63–5.97 | 4.51–4.66 / 7.81–7.82 / 5.94–6.00 | — |
| dance3 000139, 000201, 131033 (left cheek touch) | | | front-left −0.3 to +0.3 / 8.0–8.1 (head channel) / 1.3–1.6 |
| dance2 000045, 000407 | rods 3/4 2.96–3.13 / 4.11–4.25 / 4.27–4.63 | | front-left 0.0–0.8 / 8.4–8.5 / −0.6 to +0.7 |

The sway is no longer 3.0–3.8 mm optimistic but 0.6–2.0 mm. Rod 5 (right) is still the worst, by 1.4–2.0 mm, so its own rule stays (`rod_vcap_mm_s` 0, `rod_tau_s` 0.25). The unfiltered sway reads 1.5–2.6 mm below its contact level, as it should.

*Head margin from the approach speed* (`experiments/05_filter_v2/head_rule_calibrate.py`, `experiments/05_filter_v2/results/head_rule.{txt,json}`). The regional bias is replaced by a rule like the rods'. Per region, the predicted clearance must stay ≥ `head_static_mm` + min(`head_cap_mm`, `head_tau_s` × (v − `head_vfloor_mm_s`)) + `head_margin_mm` (0.3). Here v is the closing speed of the predicted minimum head clearance over the last 100 ms, within 15 mm of the shell. Calibration uses 32 labelled head contacts (dance3, helpful1, lonely1, fear1, dying1, headbanger_combo, irritated2, the touching originals and dying1 optimised) and 39 no-hits: side_peekaboo v1 and v2, curious1, scared1 v1, the v2 runs of lonely1, fear1 and headbanger_combo, and the 12 "no visible change" moves. Each run is predicted with the coupled model from its logged targets, every 10 ms. The search (vfloor shared, tau and cap per region, the static term the largest no no-hit violates, at least 0) finds:

| region | static | tau | cap | binding no-hit / caught hits |
|---|---|---|---|---|
| front | 0.00 mm | 0.06 s | 6 mm | scared1 v1 (1.1 mm, slow), headbanger_combo v2 (6.2 mm at 139 mm/s); dying1, helpful1 |
| front-left, left | 1.10 | 0.08 | 2 | scared1 v1 (1.1 mm at 14 mm/s); dance3 v2 (1.5 mm at 30 mm/s), dance3 v1 |
| back-left | 4.21 | 0.08 | 8 | fear1 v2 (4.3 at 14); fear1 |
| back | 0.02 | 0.045 | 8 | curious1 (2.4 mm at 45 mm/s); headbanger_combo v1 (6.0 mm at 148 mm/s), fear1 |
| back-right | 3.98 | 0 | 2 | curious1 (at the back border) |
| front-right, right | 2.35 | 0.045 | 2 | lonely1 v2 (2.4 at 13); helpful1, lonely1, irritated2 |

The floor is `head_vfloor_mm_s` 25 mm/s. Left and right have no labelled run near them and take the front-left and front-right values. With the filter's blending at the region borders, all 32 hits break the rule in their labelled region (worst: dance3 v2's cheek, 0.32 mm inside) and no no-hit does (closest: curious1 v1, 0.01 mm). One no-hit, dance3 v2 at 23:27 ("only the rods now"), is predicted as close as the 00:02 cheek touch (1.4 against 1.5 mm, same speed), so it is left out as borderline. The retract poses keep G6. The slow approaches now get much further: side_peekaboo's front-left need goes from 9.5 mm (3 + 6.5) to 1.4 mm at rest. `head_target_mm` (3 mm) stays the margin on commanded poses. `head_bias_mm` stays in the file for the native port only.

*Fidelity, before (#30) → after (Python, `experiments/05_filter_v2/results/filter_v2_eval.txt`):*

| move | modified ticks | velocity correlation | amplitude |
|---|---|---|---|
| side_peekaboo | 67 → 39 % | 0.86 → 0.98 | y 1.00, z 0.65 → 0.96, pitch 0.62 → 0.87; velocity sign changes 431 → 367 (original 63; #30 reported 426 for the same plan), projected ticks 109 → 91 |
| side_to_side_sway | 76 → 82 % | 0.98 → 0.96 | y 0.88 → 0.83; held ticks 1 → 23, bisected 0 → 15 |
| dance3 | 28 → 22 % | 0.89 → 0.85 | y 1.00, z 1.00 → 1.29, pitch 1.05 → 1.06 |
| dance2 | 37 → 34 % | 0.94 → 0.91 | pitch 0.93 → 0.99 |
| dying1 | 88 → 86 % | 0.73 → 0.69 | y 0.85 → 0.78 |
| library (107 moves) | 22.2 → 16.4 % (no predicted contact: 5.4 → 3.7 %, 44 → 50 untouched) | 0.88 → 0.88 (mean of the modified moves; 15 better by > 0.03, 6 worse) | |

The 12 unchanged moves stay unchanged (downcast1 back to 0 ticks; curious1 1 tick, 1.9 mm). Changes to watch:

- chin_lead: velocity correlation 0.97 → 0.82.
- groovy_sway_and_roll is now modified (0 → 52 %, correlation 0.98): it is lateral, as the sway.
- The rod step exaggerates more on reprimand2 (y 1.72, pitch 2.19), go_away1 (y 2.22) and incomprehensible2 (x 1.58).
- dying1's y drops to 0.78.

Predicted contacts under the new criteria (head rule, rod criterion): none on any v2 output outside the retract poses, in the labelled moves, the 107 library moves and the 6 limit sweeps, as before. The originals read 37 head contacts instead of 35, a new criterion. Cost per tick (Python, Mac): 8.5 ms mean against 8.7, p99 350 → 412 ms. That run used the first search's rule values; the final run read 14.3 ms with a calibration running alongside.

**Rods: the operator's simple model, tested (first calibration).** The rods only reach the shell where they cross the rim of the opening, so a cheap test is enough. The rim is not flat (its crest is at z 150 mm at the front, 133 at the back and 104 on the sides), so a single horizontal plane does not fit it. The test therefore uses one entry per degree of azimuth, built from Pollen's visual shell mesh:

- the lip: the innermost point within 8 mm of the local crest;
- the inner wall, every mm down to 25 mm below the crest. Without these rows the test missed contacts: the back lip curls inward, and a rod tilted back touches the wall about 10 mm below it.

Per rod, from the IK the filter already computes, the test does three steps:

- one intersection of the rod with the lip height at its azimuth;
- point-to-segment distances to the table entries within ±8° of the crossing;
- the effective radius is subtracted.

Results on the predicted poses of the labelled logs (`experiments/06_rods/results/rod_lip_eval.txt`):

| run (predicted pose) | label | rim lip at 4.4 mm | nominal capsules (rim60, 2.5 mm shaft, 6 mm sockets) |
|---|---|---|---|
| side_to_side_sway | rod hit | −0.74 mm | +1.06 |
| dance2 (11 runs, original and v1) | rod hit | −0.38 to −0.70 | +0.68 to +1.00 |
| curious1 (6 runs) | no hit | +0.31 to +0.38 | +2.03 to +2.09 |
| downcast1 (2 runs) | no hit | +1.69 to +1.76 | +1.63 to +1.77 |
| proud3 (library prediction) | no hit | +5.7 | |

- **Labels.** One effective radius of 4.4 mm reproduces all 5 labelled moves (22 runs), on both sides and at the back. The nominal 2.5 mm shaft separates nothing:
  - on predicted poses it flags no run;
  - on measured poses it flags curious1 (−0.3 mm) and misses side_to_side_sway (+0.4).
- **Socket spheres.** The 6 mm socket spheres do not matter for these labels: no socket is the closest part in any of these runs. The shaft decides.
- **Where the 4.4 mm comes from.** It is the nominal shaft (2.5 mm) plus the model's error on the rods. On curious1, for example, the measured rods sit 2–3 mm closer to the back lip than predicted.
- **Against the capsule reference.** On the library targets (14,125 rod frames within 12 mm), the lip test against the rod capsule and Pollen's full visual mesh gives:
  - centre-line differences: mean 0.10 mm, maximum 1.92;
  - at 4.4 mm: 2 false-safe and 0 false-unsafe out of 1,276 flagged frames, with the same 16 moves flagged.
- **Cost.** 0.18 ms per pose in Python against 0.85 ms for the capsule model. The test is about 2,600 point-segment distances, so it should take a few µs in native code (not measured).
- **y amplitude, rods off / on:** dying1 0.86 / 0.89, side_peekaboo 1.00 / 1.00, side_to_side_sway 1.00 / 0.98. The rod step costs no y amplitude.

The alternatives the operator suggested (a tilt limit per rod, a 2D table over the head's x and y) were not needed.

## Evaluation (offline)

Pipeline: original targets, then each filter's output, then the predicted measured pose, using the daemon's
IK and the tracking model as above (`experiments/05_filter_v2/results/filter_v2_eval.txt`). A **predicted contact** means the head is
within 0.1 mm of its region's contact level (H), or a rod meets the calibrated approach-speed criterion
c < min(8 mm, 0.1 s × (v − 20 mm/s)) (R). The bias equals the
labelled v1 minimum in its region, so the check that v1 predicts these contacts is partly circular: it checks
that the labelled contacts are at or below their region's level. The useful part is that v2 keeps 3 mm above
that level. Ticks modified counts changes above 1 mm or 1°; velocity correlation and amplitude ratio are
measured per body-frame axis against the original.

| move (operator label with v1) | pred. contact orig / v1 / v2 | head slack v1 / v2 | rod v1 / v2 | modified v1 / v2 | vel. corr v1 / v2 | y amplitude v1 / v2 |
|---|---|---|---|---|---|---|
| helpful1 (clack) | H / H / – | −4.9 / +0.1 | | 30 / 24 % | 0.93 / 0.97 | 0.86 / 1.00 |
| lonely1 (light) | H / H / – | −3.6 / +0.1 | | 23 / 37 % | 0.97 / 0.94 | 1.00 / 1.00 |
| fear1 (heavy) | H / H / – | −3.0 / +0.3 | | 27 / 30 % | 0.82 / 0.98 | 0.65 / 1.00 |
| headbanger_combo (clack) | H / H / – | −3.1 / +2.0 | | 71 / 82 % | 0.94 / 0.94 | – |
| dance2 (rod, light shell) | HR / HR / – | −4.4 / +0.1 | −7.5 / +1.7 | 28 / 33 % | 0.88 / 0.94 | 0.91 / 1.00 |
| irritated2 (light) | H / H / – | −6.0 / +0.2 | | 48 / 52 % | 0.83 / 0.84 | 0.97 / 0.98 |
| side_to_side_sway (rods, original) | R / R / – | | −5.1 / +3.2 | 0 / 72 % | 1.00 / 0.99 | 1.00 / 0.89 |
| dying1 (light) | H / H / – | −4.0 / +0.2 | | 83 / 87 % | 0.60 / 0.66 | **0.60 / 0.89** |
| side_peekaboo (none, less y) | H / H / – | −3.1 / +0.0 | | 87 / 62 % | 0.84 / 0.85 | **0.81 / 1.00** |
| waiting, mini-deep-sleep, toc-toc-toc (G6) | H / H / H (allowed) | | | 100 / 2 % | | |
| 12 unchanged moves | – / – / – | | | 0–64 / 0–9 % | | |

**The six labelled v1 contacts** (helpful1, lonely1, fear1, headbanger_combo, dance2, irritated2) are predicted as contacts under v1 and cleared under v2.

**y amplitude:** dying1 goes from 0.60 to 0.89 and side_peekaboo from 0.81 to 1.00. dying1 now loses mostly z and pitch (0.94, 0.79), and its roll range grows to 1.19× (the correction rolls the head the other way during the slump).

**Retract poses:**

| move | output min | request min | approach speed below 5 mm | final deviation | max deviation |
|---|---|---|---|---|---|
| waiting | −1.50 mm | −1.50 mm | ≤ 5.0 mm/s | 0 | 1.2 mm |
| mini-deep-sleep | −1.63 | −1.80 | ≤ 5.9 | 0 | 1.1 |
| toc-toc-toc | −1.55 | −1.66 | ≤ 5.9 | 0 | 1.5 |

The head goes all the way down and stays there. v1 modified 100 % of these ticks.

**Unchanged moves** (yes1, no1, curious1, cheerful1, welcoming2, laughing2, understanding2, thoughtful2, simple_nod, yeah_nod, amazed1, downcast1):

- 8 have no tick over 1 mm or 1°, and thoughtful2 has one, at 1.0 mm.
- downcast1 has 6 % of ticks changed, at most 1.0 mm and 1.3°: its predicted front-right clearance (4.8 mm) is just under the new 6 mm margin.
- cheerful1 (9 %, up to 4.1 mm and 9°) and welcoming2 (1 %, up to 3.4 mm and 7°) change only around frames the IK cannot reach. There the original robot freezes and then jumps, and v2 rate-limits the jump.
- For comparison, v1 modified cheerful1 on 64 % of ticks, and the operator saw no change.

**Library** (107 moves, 36,778 ticks):

| | original | v1 | v2 |
|---|---|---|---|
| moves with a predicted head / rod contact | 32 / 8 | 26 / 5 | 3 (the retract poses, by design) / 0 |
| ticks modified | | 26.3 % | 19.7 % |
| on the 70 moves with no predicted contact | | 10.7 % (44 untouched) | 5.8 % (44 untouched) |
| velocity correlation of modified moves (mean) | | 0.82 | 0.87 |

The lowest predicted head slack outside the retract poses is +0.01 mm (enthusiastic2). The worst expressive
case is calming1: its rods sit near the back lip for most of the move, so v2 changes 98 % of its ticks, with a
velocity correlation of 0.10. All 25 moves of the simple page pass the live UI's plan checks:

- rim60 at 2.9 mm (retract poses: their own deepest frame), on frames and segments;
- the library speed cap;
- at most 1.25× the original's speeds, or the filter's release floor of 25 mm/s and 30°/s when the original never translates or never rotates (side_to_side_sway);
- the pollen-coarse check on every streamed segment.

**Cost:** 6 ms per tick on average in Python on the Mac (worst move p99 0.11 s, maximum 0.27 s), plus the
shaping. That is 0.1–18 s per move, 1–2 min for the page's 25 moves in the background. It is offline only.

## Native port

`experiments/08_native_cost/src/v2.rs` is Predictive clearance in Rust (PyO3 class `FilterV2`, built by `experiments/08_native_cost/glue.py:build_v2`; usage in
experiments/08_native_cost/README.md). One core with two modes.

- **Whole move known (full mode)** gets the whole requested move, as the Python filter does. It runs the same steps with the same arithmetic.
- **Live (causal mode)** is for the daemon hook `(head_pose, body_yaw, now) -> (head_pose, body_yaw)`, one call per tick, with no future input:
  - the lag model runs on the history of the outputs already sent;
  - the request is extrapolated over the 140 ms horizon (constant velocity by default; constant acceleration clamped; or hold);
  - shaping corrections are kept per tick, and a correction found for a future tick accumulates over the following ticks, in place of the full mode's 3 rounds;
  - everything else is the full mode's: the regional head margins, the rod step with the approach-speed rule, G6, the speed rule (request peak over the last 0.5 s, with the release floor), the gate and hold;
  - the slide projects onto the binding constraint only, because the full mode's finite-difference projection costs about 50 gate evaluations;
  - head queries go through a two-stage cascade, and the rod test has its own stage 1 (below);
  - work per tick is bounded by a query cap (600 GJK calls, split between shaping and the gate; out of budget, the best checked candidate is kept or the output held) and a deadline (off by default; an overrun holds the last accepted output, three in a row latch).

The factory is `reachy_collision.daemon_hook:make_filter_v2_causal` ("v2-causal").

All tunable values are read from `reachy_collision/filter_v2_config.json`, by Python and native alike: the head bias per region, the rod rule per rod (rods 1..6, which covers the per-side tuning of rod 5, #30), the lag models and the release floor. The exception is `shape_smooth_ticks` (#30), which is Python only until the native port has it.

**Parity, full mode against Python** (`experiments/08_native_cost/v2_parity.py`, `experiments/08_native_cost/results/v2_parity_mac.txt`; the 25 live-UI moves plus 15 library moves, 39 distinct). 34/39 moves are identical: same class on every tick, output within 0.1 mm / 0.1°. The predicted-contact verdicts are identical on all 39. The other five:

- **dance3, calming1, dance2, irritated2.** The Python filter moves by as much against itself when its input moves by 1 nm: 20.8 mm, 5.7 mm, 0.13 mm and 0.13°. In dance3 and calming1 the rod projection is ill-conditioned: rods approach at 280–320 mm/s and corrections reach 20 mm per tick. Every individual correction matches to 1e-6.
- **jackson_square.** One tick sits on the gate boundary (0.33 mm).

The native full mode is 4.3× faster per move.

**The cascade (causal mode).** Every head query is answered in two stages, in the same Rust runtime (`experiments/08_native_cost/src/lib.rs`, `Core::for_each_piece_bound` and `Core::best_contact`; `experiments/08_native_cost/src/v2.rs`):

1. **Stage 1, a cheap lower bound, no narrow phase.** Per rim60 piece, the best of three bounds of the signed distance, each exact: the bounding spheres; the separating axis along the last GJK normal of that piece (two hill-climbing support calls, warm-started, so nearly exact while the pose moves little); and the separating axis between the sphere centres. For the regional slack, each piece's bound also subtracts the largest bias its head witness can have: the witness lies within |d| of the piece, so its azimuth lies within asin(|d| / r) of the piece's azimuth interval. That bound is precomputed per piece for 12 steps of |d|, rounded up.
2. **Stage 2, the exact rim60 + hull GJK/EPA**, only when stage 1 cannot settle the pose. Stage 1 settles a pose when its bound is at least `cascade_band_mm` above the decision (10 mm, in slack units). A settled value is therefore at least 10 mm, so it never becomes a negative floor, and the reported clearances above 10 mm are lower bounds. When stage 2 runs, it is best-first: pieces are queried in the order of their stage-1 bounds, and only while a bound is below the best value found.

**Rod stage 1 (causal mode, `rod_cascade`, on by default).** The rod test returns, per rod, the centre-line distance to the rim band within a window of 17 azimuths, or the window's sphere bound when that bound is above 15 mm (the far-rod shortcut). Stage 1 is a lower bound of that value, one segment-segment distance per capsule (`RodLip::prepare` in `experiments/08_native_cost/src/v2.rs`):

- one capsule around the 17 azimuth spheres of the window, whose axis is the chord between the end spheres (this bounds the sphere bound);
- six capsules around the rows of three azimuths each, covering the window; their minimum, capped at 15 mm, bounds the exact distance.

The value is at least the larger of the two. The exact search then runs only where a rod value can still matter, lowest bound first:

- every rod of the current tick's predicted pose, because that row is kept in the rod history;
- every rod whose bound is below the 12 mm speed band, so the approach speeds are unchanged;
- every rod whose bound minus its requirement (at the approach speeds) and margin does not clear the lowest slack resolved so far. This applies to the predicted rod slack and its worst pose; for the shaping step, only the sign of each pose's slack is needed; for the reported rod clearance, the bound minus the larger lip radius is used.

Every other rod is strictly above the minimum and outside the speed band. Its bound stands in for its value, so the slack, the worst pose, the speeds and every reported value come out bit-identical. Inside the exact search, a capsule around each azimuth's rows (about 1 mm) prunes whole azimuths before their row groups are scanned. Only points strictly closer can replace the best one, so the result is the same.

- **Conservative.** `experiments/08_native_cost/cascade_check.py` also checks the rods (`experiments/08_native_cost/results/v2_cascade_check.txt`): on 698,874 rod values (the library, the limit sweeps and their moved copies), the bound never exceeds the rod test's value or the exact window distance (0 violations, a margin of 1e-4 mm set against round-off). Tightness within 20 mm: p50 1.7 mm, p90 4.0 mm. The test is `test_cascade_stage1_is_conservative`.
- **Bit-identical.** Every causal output and every field of `last` (except the timings) is identical with and without the rod stage over the 107 library moves and the labelled and typical moves, compared tick by tick against main (`test_rod_cascade_changes_cost_only` covers dying1, dance3 and chicken_peck).
- **Share settled.** 61 % of the rod values never reach the exact search (`safeshell-bench`, labelled and library alike). Per ordinary tick, the rod values computed fall from 108 to 41, and the exact window searches among them from 71 to 37.

- **Stage 1 is conservative.** `experiments/08_native_cost/cascade_check.py` (`experiments/08_native_cost/results/v2_cascade_check.txt`) checks 127,377 poses: every pose of the 107 library moves and the 6 limit sweeps, plus two copies of each moved by up to 12 mm and 12°, which reach deep inside the shell. The bound never exceeds the exact value: 0 violations for the distance and 0 for the regional slack. The largest excess is 1e-13 mm, which is round-off. The bound as the filter calls it, with an acceptance threshold (5, 13 or 30 mm), never exceeds the exact value either. Pieces skipped by their sphere bound count at the threshold, and an early stop returns −inf. The test is `experiments/08_native_cost/tests/test_v2_native.py::test_cascade_stage1_is_conservative`.
- **Same decisions.** With no budget, the causal outputs with and without the cascade are bit-identical (`test_cascade_changes_cost_only`). The cascade changes the cost only.
- **Stage-1 figures.** Over the labelled and typical moves (`python -m reachy_collision.bench`), 26 % of the stage-1 bounds settle the request without narrow phase and 74 % go on to GJK. Most of the head requests of these moves sit within the 10 mm band of the rim. The predicted poses of far ticks mostly never reach stage 1: the displacement bound from the last exact pose settles them first. The gain is in stage 2, which takes 1.5–2.5 GJK calls per exact query against 6–17 before (best-first, warm-started normals). GJK calls per tick: p50 62 → 9, p99 630 → 138. The 600 cap is never reached on the labelled moves (before: 643 budget ticks on side_peekaboo, 70 on dying1). A band of 0 mm (stage 1 settles everything it can) makes more poses settle but costs as much, because the remaining exact queries are the expensive ones.

Three other changes, all exact: the causal gate evaluates the candidate once and decides from that evaluation, instead of a gate check followed by the slide's own evaluation; the gate's early exit checks the rods or the head poses first, depending on which last rejected a candidate, and computes the rods once; and the head hull's support search starts from a cube-map table of maximising vertices.

**Causal against full** (`experiments/08_native_cost/v2_eval.py`, `experiments/08_native_cost/results/v2_native_eval.txt`). Both outputs go through the same lag-model prediction. Slack is the min predicted head slack (≥ 0 keeps 3 mm above the region's contact level). Rod is the calibrated rod criterion (< 0 is a predicted hit). Causal values are given as before → now (before: 07151e0, `max_queries` 600 binding).

| move | head slack full / causal | rod full / causal | modified full / causal | y amplitude full / causal | velocity corr. full / causal |
|---|---|---|---|---|---|
| helpful1 | +0.05 / +0.00 | +6.4 / +6.4 | 24 / 23 % | 1.00 / 0.96 → 0.95 | 0.97 / 0.92 |
| lonely1 | +0.12 / +0.15 | +7.6 / +7.8 | 37 / 35 % | 1.00 / 1.00 | 0.94 / 0.91 |
| fear1 | +0.26 / +0.01 | +4.8 / +4.8 | 30 / 36 % | 1.00 / 0.97 | 0.98 / 0.85 |
| headbanger_combo | +1.98 / +1.15 → +1.23 | +15.6 / +14.6 | 82 / 74 % | – | 0.94 / 0.94 → 0.93 |
| dance2 | +0.10 / +0.00 | +1.7 / +2.3 | 33 / 39 % | 1.00 / 0.99 | 0.94 / 0.92 |
| dance3 | +0.28 / +0.04 | +2.1 / +2.6 | 24 / 28 % | 1.00 / 0.99 | 0.93 / 0.95 → 0.96 |
| side_to_side_sway | +10.8 / +10.6 | +3.2 / +2.4 | 72 / 58 % | 0.89 / 0.93 | 0.99 / 0.99 |
| dying1 | +0.18 / +0.00 | +0.7 / +1.4 → +0.3 | 87 / 86 % | 0.89 / 0.83 → 0.86 | 0.66 / 0.48 → 0.59 |
| side_peekaboo | +0.03 / −0.00 | +7.7 / +9.4 → +7.2 | 62 / 78 → 54 % | 1.00 / 0.85 → 1.00 | 0.85 / 0.29 → 0.83 |
| waiting, mini-deep-sleep (G6) | same as full | | 2 / 2 % | | |
| 10 typical moves | same as full (≥ +0.2) | ≥ +0.5 | 0–31 / 0–31 % | 1.00 / ≥ 0.95 | ≥ 0.71 |

All labelled contacts are cleared in both modes. Over the library (107 moves, `experiments/08_native_cost/results/v2_native_eval_library.json`), causal mode also clears every predicted head and rod contact: min head slack −0.001 mm (before −0.01), min rod criterion +0.10 mm. It modifies 21.0 % of ticks (before 22.0 %) against 19.7 % for full mode, with a mean velocity correlation of 0.85 (before 0.83) against 0.88.

What the changes cost in fidelity and margins, against 07151e0:

- **Gains.** With no budget truncation, side_peekaboo no longer holds and catches up: y amplitude 0.85 → 1.00, velocity correlation 0.29 → 0.83. dying1 goes from 0.83 to 0.86 and from 0.48 to 0.59.
- **Losses.** The predicted rod criterion drops where the budget used to hold the head back, which kept the rods away as a side effect: dying1 +1.4 → +0.3 mm, side_peekaboo +9.4 → +7.2 mm. Both still clear the calibrated rule, and dying1's own rod gate is +0.01 mm. Velocity correlation falls by 0.01 on headbanger_combo and helpful1's y amplitude by 0.01; both come from the tail checks.
- **Latency.** Unchanged: the same outputs, one call per tick.

Where causal is still worse than full, and why:

- **Late, larger corrections.** Without the request ahead, a correction starts only when the extrapolated request or its prediction shows the violation, at most 140 ms ahead. It arrives later and is larger. fear1: max deviation 9.7 against 3.4 mm, velocity correlation 0.85 against 0.98. dying1: velocity correlation 0.59 against 0.66.
- **Changes on clear typical moves.** Constant-velocity extrapolation overshoots at reversals and finds violations the request never reaches. The typical moves then change slightly where full mode leaves them alone: cheerful1 31 % of ticks (full 9 %), curious1 4 % (full 0 %, up to 7.7 mm, rod rule), yeah_nod 8 % (≤ 0.5 mm).
- **Less conservative.** side_to_side_sway is less conservative causally (rod gate −0.01 against +0.28, 58 % against 72 % of ticks) because each tick adds only one predicted correction.

**Cost per tick on the Mac** (M2 Pro, single process, µs p50 / p99 / max; labelled and typical moves, 8,807 ticks; library in brackets; before = 07151e0):

| class | causal before | causal now | full mode, gate only |
|---|---|---|---|
| ordinary | 400 / 1,139 / 2,131 | 177 / 367 / 441 (167 / 354 / 668) | 678 / 858 / 1,010 |
| shaped | 679 / 2,222 / 2,669 | 282 / 670 / 816 | 714 / 1,014 / 1,247 |
| projected | 1,716 / 2,583 / 2,990 | 546 / 771 / 1,001 | 7,079 / 21,632 / 34,397 |
| bisected | 1,802 / 3,135 / 3,204 | 884 / 1,250 / 1,273 | 1,308 / 7,894 / 10,568 |
| held | 2,406 / 2,800 / 2,918 | 773 / 1,028 / 1,034 | 674 / 722 / 725 |
| allowed (G6) | 222 / 1,074 / 1,144 | 26 / 132 / 159 | 81 / 382 / 411 |
| all | 538 / 2,577 / 3,204 (457 / 2,596 / 5,982) | **208 / 915 / 1,273** (191 / 957 / 1,810) | 680 / 9,347 / 34,397 |

The causal p99 target of ≤ 1 ms on the Mac is met: 0.92 ms (library 0.96 ms), with a worst tick of 1.3 ms (library 1.8 ms). A cap of 150 queries is now reached on 70 ticks, 56 of them on side_peekaboo, and changes fidelity by at most 0.01 (`experiments/08_native_cost/results/v2_native_eval_cap150.txt`). Before, the same cap collapsed side_peekaboo and dying1. The full mode's shaping adds about 80 µs per tick (median per move).

**CM4.** 07151e0 was measured on the robot's CM4 (aarch64 wheel, daemon backend stopped, single process; `experiments/08_native_cost/results/v2_native_cm4_knobs.txt`). Causal p50/p99 over all ticks was 3.9/13.9 ms, with ordinary ticks at 3.2/6.6 ms; that is 5–8× the Mac. The knobs trade fidelity for cost and leave p50 where it is:

- `max_queries` 300: 3.9/9.3 ms, side_peekaboo y amplitude 0.00;
- `max_queries` 150: 3.9/7.1 ms, worse still;
- `extrapolate=hold`: 3.6/15.1 ms, worst head slack −0.48 mm;
- `shape_rounds` 1 and `proj_iters` 4: no change;
- `skip_bound=False`: 2× slower.

**CM4, measured with the cascade** (8c8f9ee, `safeshell-bench`, daemon backend stopped; `experiments/08_native_cost/results/v2_native_cm4_cascade.txt`, per-move figures in the `.json` files next to it). The rim60 geometry build on the CM4 took 37 s.

| CM4, causal, ms p50 / p99 / max | before (07151e0) | cascade |
|---|---|---|
| labelled + typical, all ticks | 3.9 / 13.9 / 18.7 | **1.9 / 6.9 / 9.8** |
| ordinary | 3.2 / 6.6 / 11.0 | 1.6 / 2.7 / 3.4 |
| projected | 10.5 / 14.6 / 16.4 | 4.1 / 5.3 / 7.2 |
| bisected | 13.0 / 18.7 / 18.7 | 6.6 / 9.8 / 9.8 |
| held | 12.0 / 16.2 / 18.0 | 6.2 / 7.3 / 7.6 |
| library (107 moves), all ticks | – | 1.7 / 9.3 / 14.0 (held 8.9 / 11.6, bisected 7.2 / 11.0) |
| labelled, cascade off | – | 1.9 / 10.6 / 12.8 |

The CM4 runs at 7–9× the Mac: ordinary 1,643 against 179 µs, and the p99 6.9 ms against 0.94 ms. The p99 target of ≤ 5 ms is **missed**, on the bisected and held ticks (5–7 gate evaluations each).

**understanding1: no output on all 197 ticks.** Every frame of this move is out of reach of the daemon's IK (NaN on stewart 1 or 2), so 07151e0 also flagged all 197 ticks `unreachable`. The daemon would have kept its joints for the whole move either way, because its own IK fails. After the fail-safe fix, the unreachable seed was reported as an `error` on every tick. It is now an unreachable seed: no output (`no_safe_output`, the adapter raises), no error and no latch, and the first reachable request seeds normally (test `test_enforce_seed_failure_returns_no_pose`, and the adapter test). Over the library, the only change in error, budget, deadline, latch or unreachable flags against 07151e0 is understanding1's `no_safe_output`; the 21 moves that hit the budget at 07151e0 no longer do.

**Where the remaining time goes** (Mac, labelled and typical moves, timers around each stage, causal mode):

| stage | share |
|---|---|
| rod-lip test (`RodLip::per_rod_bounded`, 6 rods × 18 predicted or current poses per ordinary tick; 62 exact window searches, about 110 row-group bounds and 150 point distances each) | 33 % |
| exact regional GJK (stage 2) | 26 % |
| FK of the predicted poses (`fk6`, chord Newton on the analytic IK: about 34 FK and 270 IK per ordinary tick) | 23 % |
| target contact (stage 2) | 9 % |
| stage-1 bounds, IK of the request, lag model, rate limit and the rest | 9 % |

Ordinary ticks make about 9 GJK calls, so their 1.6 ms on the CM4 is almost entirely rods and FK.

**Exact speedups, outputs bit-identical** (labelled and typical moves plus 5 library moves, compared pose by pose against 8c8f9ee): the rod search starts from the row group that held the closest point last time, scans points with squared distances, and allocates nothing per call. The Mac goes from p50/p99 211/942 to 204/918 µs, −3 %; ordinary ticks 179 → 175 µs and bisected 905 → 875 µs. On the CM4 (×7.5) that is about 1.5 ms p50 and 6.9 ms p99, so the target is still missed.

**Rod stage 1 and the IK count** (this change; Mac, min of four runs per tick to remove the machine's noise, µs p50 / p99 / max; `safeshell-bench` single runs agree within its noise):

| class | labelled + typical, before → after | library, before → after |
|---|---|---|
| ordinary | 175 / 359 / 440 → 149 / 341 / 394 | 165 / 344 / 497 → 138 / 327 / 441 |
| shaped | 278 / 670 / 847 → 247 / 634 / 796 | 277 / 582 / 1,029 → 247 / 539 / 1,080 |
| projected | 537 / 770 / 944 → 504 / 755 / 893 | 465 / 842 / 1,091 → 444 / 829 / 1,039 |
| bisected | 890 / 1,255 / 1,303 → 869 / 1,268 / 1,294 | 898 / 1,512 / 1,878 → 813 / 1,494 / 1,763 |
| held | 780 / 1,039 / 1,044 → 699 / 1,058 / 1,131 | 793 / 1,338 / 1,393 → 532 / 1,288 / 1,360 |
| all | 206 / 921 / 1,303 → **176 / 915 / 1,294** | 187 / 932 / 1,878 → **161 / 856 / 1,763** |

The median drops by 14 %, but p99 by only 1–8 %. The slowest ticks (top 2 %) make 134 GJK calls, 73 FK and 715 IK each, against 20, 36 and 310 on average. Their cost is the head narrow phase and the FK of 4–7 gate evaluations, not the rods. **CM4 estimate** (7–8× the Mac): p50 1.2–1.4 ms, p99 6.4–7.3 ms (library 6.0–6.8 ms), max 9–14 ms. **The 5 ms target is still missed** without pipelining.

Where the ~270 IK of an ordinary tick come from: 34 FK (12 predicted head poses and 9 rod poses for the candidate, plus 7 + 7 in the shaping step), each a chord Newton on the analytic IK. That is 6.2 iterations on average (one IK each, 210 in all), 0.23 Jacobian rebuilds (6 IK each after the change, 7 before), and about 12 direct IK. The only redundant ones were the IK at the Jacobian's base point, which equals the first Newton iterate, and at the start of a second attempt, which equals the first attempt's last check. They are now reused: 278 → 270 per ordinary tick, −3 %. The rest is the convergence path itself. Fewer iterations (better seeds, a fresh Jacobian, Broyden updates) change the FK result at about 1e-10 and so the outputs, as the cached-Jacobian trial below showed.

Other ideas from the review do not keep the outputs bit-identical, and none of them gave a measured gain:

- **Caching predicted poses across ticks or across candidates.** The only candidate-independent prediction is the rod channel's row 0, and its FK depends on the candidate's seed (Newton path), so results differ at 1e-10.
- **Several cached Jacobians for the FK.** Recomputes went from 15 to 0.8 per tick, but Newton iterations rose and the cost did not drop. Outputs shifted by up to 3e-9 mm, and one boundary decision flipped on chicken_peck. Reverted.
- **An incremental lag-model update.** It is a convolution over the 30-tick memory; it is a small share.
- **FK only where stage 1 needs it.** Stage 1 needs the pose, and the rods need the head-ball positions, so every predicted pose needs FK.

**Deployment options, evaluated offline** (labelled and typical moves; outputs played through the true lag model at 50 Hz; `max_queries` 600):

| option | filter cost | safety (min predicted head slack / rod criterion, labelled) | fidelity | latency |
|---|---|---|---|---|
| now (one call per tick) | Mac p50/p99 210/926 µs per tick; CM4 1.9/6.9 ms | −0.00 / +0.31 mm | mean velocity correlation 0.863; dying1 y amplitude 0.86, velocity correlation 0.59 | 0 |
| **pipelined one tick ahead on another core** | the control loop only picks up the result (µs); the filter has the whole 20 ms period, and CM4 p99 6.9 ms (library 9.3, max 14) fits | unchanged, −0.00 / +0.31: the lag model is time-invariant, so a one-tick delay shifts the predicted poses without changing them | unchanged against the delayed timeline (against the original, the 20 ms shift lowers velocity correlation, 0.86 → 0.68, from timing alone) | **+20 ms** on every command. An overrun needs a policy: hold the last applied output, as now. |
| **gate at 25 Hz, interpolate between** | one gate call every 2 ticks: Mac 139/756 µs per call (fewer predicted poses at 40 ms steps), so CM4 ≈ 1.1/5.7 ms on the gate tick and ≈ 0 on the other | −0.01 / +0.44 mm (the interpolated midpoints are not gated) | mean velocity correlation 0.863 → 0.834; fear1 0.85 → 0.76; dying1 0.59 → 0.61 and y amplitude 0.86 → 0.99 | reaction 40 ms instead of 20 ms; the lag model is fitted at 50 Hz and used at 25 Hz |
| **coarser tail** (140–320 ms) | the head channel only: one predicted pose fewer per evaluation, about 3 % | dying1+wobble replay: `tail_step_s` 0.09 −0.06 mm, a single sample at 0.26 s −1.46 mm, against −0.05 mm now | – | 0 |

The coarser tail does not keep the gap fix (the bar was ≥ −0.05 mm), so it is not implemented. The options that reach the 5 ms target on the control loop are pipelining (+20 ms latency, no change in safety or decisions) or pipelining combined with the 25 Hz gate. The recommended option is pipelining: the 20 ms is small next to the robot's own 20–57 ms dead time, and the filter's decisions stay exactly what they are.

**Pipelining is implemented, opt-in** (`SAFESHELL_PIPELINE=1`, `DaemonPoseFilterV2(pipeline=True)`; docs/daemon_integration.md). The filter runs on a worker thread one tick behind the control loop, and the native step releases the GIL. A result that is not ready is not waited for: the last output is held. In the daemon simulation (`experiments/09_daemon_hook/results/e1_daemon_sim_v2pipelined/report.txt`) the control loop's call costs 22–33 µs at the median, 32–148 µs at p99 and at most 0.8 ms (the synchronous seed). Unpipelined on the same build, it costs 0.5–0.7 ms at the median and 0.7–1.6 ms at p99, with one 37 ms outlier from the Mac. The worker took 0.4 ms p50, 1.6 ms p99 and 1.9 ms at most, with no late tick. Clearances and predicted slacks are those of the unpipelined run. On the CM4 the worker has 20 ms per tick against an estimated max of 9–14 ms.


**The lag-horizon gap: cause and fix** (`experiments/09_daemon_hook/results/e1_daemon_sim_v2causal/report.txt`). In the daemon simulation, dying1+wobble went to a predicted −1.5 mm with 07151e0. Replaying the recorded hook input offline separates the causes:

| replay of the recorded hook input (dying1+wobble) | predicted min head slack |
|---|---|
| 07151e0's behaviour (cascade off, cap 600) | −1.6 mm |
| no budget (cascade off, no cap), or the cascade with cap 600 | −0.13 mm |
| + the head checked past the horizon (`tail_s` 0.32 s, every 60 ms) | −0.05 mm |
| + the filter's rate set to the simulation's real loop rate (41.5 Hz instead of 50) | 0.0 / −0.02 mm |

1. **Main cause: the hold under an exhausted budget.** On 112 of 244 ticks the 600-query cap ran out, and the tick returned the last output unchecked. Holding is not a safe stop under lag: the fitted responses keep moving the measured pose for 0.22–0.33 s after a step, overshooting by 0.3–1.3 % (head model) and up to 3.3 % (rod model). The cascade avoids the budget exhaustion: no budget flag appears on the labelled moves. The fallback itself is unchanged: a tick that runs out of queries still holds the last output, now with its pose and yaw together, without re-checking it against the current history. A smaller cap has no checked-hold guarantee.
2. **Second cause: the horizon.** The step responses peak after the 140 ms horizon (stewart 1/2/5 at 0.22 s, 3/4 at 0.32–0.33 s), and the steady state misses the overshoot in between. The head poses are now also predicted at 200, 260 and 320 ms (`tail_s` 0.32, `tail_step_s` 0.06 in filter_v2_config.json), in Python (`Tracking.predict`, `tail_ticks`) and in Rust (`Tracking::predict`, `tail_ticks`), so full-mode parity holds (`experiments/08_native_cost/results/v2_parity_mac.txt`: 35/39 identical, verdicts 39/39). The rods keep their step (horizon and steady state), as asked.
3. **Not a cause: the steady state of the lag model**, which is the static map at the held target, as in the whole-move prediction. The release taper is not a cause either: release_s 0.3 changes nothing (−0.13 mm).
4. **Left as is: the rate.** The hook assumes 50 Hz. The mockup loop ran at about 40 Hz on the Mac, and that accounts for the last 0.05 mm. On the robot the loop runs at 50 Hz; a hook that measured its own rate would remove it.

After the fix, in the daemon simulation (enforce, `experiments/09_daemon_hook/results/e1_daemon_sim_v2causal/report.txt`): dying1+wobble −1.5 → −0.0 mm predicted, idle −0.7 → +0.1 mm. Hook cost p50 3.8 → 1.7 ms, p99 6.0 → 3.5 ms (Python call and the daemon's other threads included).

## Limits

- **One unit, one session.** The biases and the 4.4 mm rod radius are fitted on the labels they reproduce, so nothing here is held out. The next filtered session is the test.
- **The tracking model.** The coupled model (#42) is fitted at 1× on every logged run and linearised at the neutral pose: its scatter grows at extreme poses (rods far from the lip on headbanger_combo and simple_nod read 5–7 mm pessimistic), and on the sway it is still 0.6–2.0 mm optimistic at the rods. Predicted contacts are only as good as this model. A pose-dependent Jacobian (tried, scheduled on the commanded pose) did not help.
- **Look-ahead and the original reference.** Shaping uses the whole move. A live version needs the request 140 ms ahead, plus the prediction state. The "original" in the deviation numbers is the effective request: joint-saturated, with unreachable frames held in the body frame.
- **Rod-rod and horns** are not checked. The rods come no closer than 1.5 mm to each other, and the horns stay at least 4.9 mm from the shell (docs/stewart_rods.md).
- **G6 has no hardware tuning.** Its limits (5 mm, 4/s, 3 mm/s creep, 10 mm/s tangential) are prototype values that have not been measured on the robot.
