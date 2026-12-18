# Filter v2

Offline study and live-UI default, reachy_mini 1.15.1, one robot and one shell. The robot was not moved for
this work. Filter v2 is now the **Filtered (v2)** button of the live UI's simple page. The per-tick filter of
the 2026-12-17 session stays available as **Filtered (v1)** (pollen-coarse, 8 mm), and **Optimized** is unchanged.

The labels come from the operator's before/after session at 1× ([operator_session_2026-12-17.md](operator_session_2026-12-17.md),
`data/labels_operator_2026-12-17.jsonl`). v1 still touched in four places:

- **Stewart rods:** side_to_side_sway hits with its rods on both sides. dance2 filtered hits mostly with a rod.
- **Front-right cheek:** helpful1 ("clack"), lonely1 and irritated2 (light). Pollen's coarse blocks sit up to 25 mm too low in this region.
- **Back of the head:** fear1 still hits hard and headbanger_combo gives a small clack. This comes from lag and overshoot.
- **Retract poses:** waiting and mini-deep-sleep were held up and rose when they should stay down.

v1 also cost y amplitude on dying1 and side_peekaboo.

Code: `reachy_collision/filter_v2.py` (filter), `reachy_collision/rod_lip.py` (rod test),
`reachy_collision/rod_shell.py` (capsule reference), `tools/v2_eval.py`, `tools/rod_lip_eval.py`,
`tools/v2_calibrate.py`. The tunable parameters live in `reachy_collision/filter_v2_config.json`, shared with
the native port. These are the head bias per region, the rod rule per rod, the lag models and the release
floor; tuning needs no rebuild. The live UI precomputes v2 in Python at startup, v2 first. A native port in Rust
has a full mode, with the same output, and a causal mode for the daemon hook (see "Native port" below).

```sh
PYTHONPATH=. HF_HUB_OFFLINE=1 python tools/v2_eval.py --labelled --library   # results/filter_v2_eval{.txt,_all.json}, 2.5 min on 10 cores
PYTHONPATH=. HF_HUB_OFFLINE=1 python tools/v2_eval.py --calibrate             # predicted minimum per region of the v1 runs
PYTHONPATH=. HF_HUB_OFFLINE=1 python tools/rod_lip_eval.py                    # results/rod_lip_eval.{txt,json}
PYTHONPATH=. HF_HUB_OFFLINE=1 python -m pytest tests/test_filter_v2.py tests/test_live_ui.py
```

## What it does

Per tick at 50 Hz, with the request known 140 ms ahead (`reachy_collision/filter_v2.py` has the details):

1. **Geometry.** The head and shell use rim60 + the exact head hull, through native parry queries when available. The rods use the rim-lip test below.
2. **Prediction.** The tracking model of `results/overshoot_model.json` gives the pose the robot will actually reach: per-motor dead time, a second-order lag and the static Stewart offset, followed by FK. The **gate** accepts a candidate target only if three conditions hold:
   - its own clearance is at least 3 mm, segment included;
   - the predicted measured poses at every tick of the next 140 ms keep the margins, with the outputs already sent, then the candidate, then the candidate held;
   - the steady state of the candidate held keeps them too.

   Because the gate checks the candidate held, holding the last output always remains acceptable.
3. **Look-ahead shaping.** A correction is computed for every request frame:
   - on its target;
   - on the predicted measured pose of the shaped sequence, applied 2 ticks earlier, in 3 rounds.

   Each correction is spread over the 140 ms before and after the frame, so the output starts to deviate before the request becomes unsafe and rejoins it smoothly. If the gate refuses a candidate, the filter tries in order:
   - a projection onto the gate's own constraint, so the output slides along the boundary;
   - a bisection from the last output;
   - holding the last output.
4. **Margins.**
   - **Head-shell:** 3 mm on targets. On predicted poses, 3 mm plus a regional bias, the predicted minimum of the labelled v1 runs that touched in that region (below).
   - **Rods:** the effective radius is calibrated on predicted poses (4.4 mm), and a 0.15 mm margin is added for the lip model.

   When the head is pinched between two walls, every piece within the bias spread is checked, because the witness returned by a single query is arbitrary.
5. **Expressiveness.** Corrections use a weighted projection that costs y 4× and head yaw 10× more than x, z, roll and pitch. An axis pushed further from neutral than the request costs 10× more, so the filter reduces motion and never exaggerates it. In practice it removes contact with z, roll and pitch and keeps y. When the rods are the constraint, the correction is driven by the rod gradient alone, so the rods are a second step applied only when violated, under the same gate and speed rules.
6. **Retract poses (G6).** waiting, mini-deep-sleep, toc-toc-toc and sleep are on the allowlist. They are never held up and follow the request with two limits:
   - below 5 mm, the approach speed toward the shell is at most 4/s times the clearance left to the request's own clearance, but never less than 3 mm/s;
   - within 2 mm of the shell, the closest head point moves tangentially at most 10 mm/s.
7. **Speed and reach.** Each step is at most 1.2× the request's peak step, with a floor of 25 mm/s and 30°/s, in both the body frame and the world frame. When the IK has no solution, the head keeps its last reachable body-frame pose while the body yaw follows, so the output no longer jumps when the request becomes reachable again.

## Calibration

**Head bias by region.** The bias is the predicted minimum clearance of the v1 runs labelled as touching in that region (`tools/v2_eval.py --calibrate`). Azimuth is measured in the body frame, with 0° at the front and 90° to the left. Each region is a 45° sector, blended into its neighbours over ±7.5°.

| region | bias | from |
|---|---|---|
| front | 2.6 mm | dying1 |
| front-left | 4.9 | dance3 |
| left, right | 3.0 | (no labelled contact; front-right value) |
| back-left | 6.7 | fear1 |
| back, back-right | 5.6 | headbanger_combo |
| front-right | 3.0 | dance3, lonely1 2.4, helpful1 1.1, irritated2 0.0 |

The predicted minimum of a labelled contact sits up to 6.7 mm above zero. Even the measured pose of fear1 reads +2.7 mm. The model is optimistic exactly where the contacts happened.

**Rods, update after the robot retest (2026-12-17, 22:40).** With v2, the rods still hit on dance2 and side_to_side_sway. The 4.4 mm radius below failed for two reasons:

- the tracking model predicted the rod positions 0.6–4 mm too optimistically;
- a pure distance threshold cannot separate the labels on measured poses: curious1 comes closer than dance2 does under v2, but slowly.

The rod channel now uses a tracking model refitted on all 150 runs at 1× (`results/overshoot_model_rods.json`). Its criterion depends on the approach speed: a rod hits when its centre-line distance c < τ·v (τ = 37.5 ms calibrated, R = 0). The filter applies 55 ms, caps the requirement at 4.5 mm and adds a 0.25 mm margin. The head channel is unchanged. The details are in [stewart_rods.md](stewart_rods.md#filter-v2-retest-the-rods-on-the-measured-poses-2026-12-17-2240), and the evaluation table below uses this model. The rest of this section is the first calibration, kept for the record.

**Second update (23:25 retest).** The rods still touched slightly (dance2, dance3) or on both sides (side_to_side_sway). The robot approached the lip 1.6–3× faster than predicted at the closest point. The rod rule is now an approach-speed cap: need c ≥ min(8 mm, 0.15 s × (v − 20 mm/s)) + 0.3 mm (calibrated contact: 0.1 s, all 20 hit runs and 30 clear runs separated; [stewart_rods.md](stewart_rods.md#second-retest-an-approach-speed-cap-near-the-lip-2026-12-17-2325)). The cost is side_to_side_sway y amplitude 0.89 (velocity correlation 0.99, 72 % of ticks modified, ≤ 16.5 mm), dance2 1.00 / 0.94, dance3 1.00 / 0.85, dying1 0.89 / 0.66, side_peekaboo 1.00 / 0.85. The typical moves are unchanged; enthusiastic1 and neck_recoil now change on 4–5 ticks (≤ 1.7 mm).

**Rods: the operator's simple model, tested (first calibration).** The rods only reach the shell where they cross the rim of the opening, so a cheap test is enough. The rim is not flat (its crest is at z 150 mm at the front, 133 at the back and 104 on the sides), so a single horizontal plane does not fit it. The test therefore uses one entry per degree of azimuth, built from Pollen's visual shell mesh:

- the lip: the innermost point within 8 mm of the local crest;
- the inner wall, every mm down to 25 mm below the crest. Without these rows the test missed contacts: the back lip curls inward, and a rod tilted back touches the wall about 10 mm below it.

Per rod, from the IK the filter already computes, the test does three steps:

- one intersection of the rod with the lip height at its azimuth;
- point-to-segment distances to the table entries within ±8° of the crossing;
- the effective radius is subtracted.

Results on the predicted poses of the labelled logs (`results/rod_lip_eval.txt`):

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
IK and the tracking model as above (`results/filter_v2_eval.txt`). A **predicted contact** means the head is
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

`native/src/v2.rs` is filter v2 in Rust (PyO3 class `FilterV2`, built by `native/glue.py:build_v2`; usage in
native/README.md). One core with two modes.

- **Full mode** gets the whole requested move, as the Python filter does. It runs the same steps with the same arithmetic.
- **Causal mode** is for the daemon hook `(head_pose, body_yaw, now) -> (head_pose, body_yaw)`, one call per tick, with no future input:
  - the lag model runs on the history of the outputs already sent;
  - the request is extrapolated over the 140 ms horizon (constant velocity by default; constant acceleration clamped; or hold);
  - shaping corrections are kept per tick, and a correction found for a future tick accumulates over the following ticks, in place of the full mode's 3 rounds;
  - everything else is the full mode's: the regional head margins, the rod step with the approach-speed rule, G6, the speed rule (request peak over the last 0.5 s, with the release floor), the gate and hold;
  - the slide projects onto the binding constraint only, because the full mode's finite-difference projection costs about 50 gate evaluations;
  - work per tick is bounded by a query cap (600 GJK calls, split between shaping and the gate; out of budget, the best checked candidate is kept or the output held) and a deadline (off by default; an overrun holds the last accepted output, three in a row latch).

The factory is `reachy_collision.daemon_hook:make_filter_v2_causal` ("v2-causal").

All tunable values are read from `reachy_collision/filter_v2_config.json`, by Python and native alike: the head bias per region, the rod rule per rod (rods 1..6, which covers the planned per-side tuning of rod 5 and the back rods 3/4), the lag models and the release floor.

**Parity, full mode against Python** (`native/v2_parity.py`, `native/v2_parity_mac.txt`; the 25 live-UI moves plus 15 library moves, 39 distinct). 34/39 moves are identical: same class on every tick, output within 0.1 mm / 0.1°. The predicted-contact verdicts are identical on all 39. The other five:

- **dance3, calming1, dance2, irritated2.** The Python filter moves by as much against itself when its input moves by 1 nm: 20.8 mm, 5.7 mm, 0.13 mm and 0.13°. In dance3 and calming1 the rod projection is ill-conditioned: rods approach at 280–320 mm/s and corrections reach 20 mm per tick. Every individual correction matches to 1e-6.
- **jackson_square.** One tick sits on the gate boundary (0.33 mm).

The native full mode is 4.3× faster per move.

**Causal against full** (`native/v2_eval.py`, `results/v2_native_eval.txt`). Both outputs go through the same lag-model prediction. Slack is the min predicted head slack (≥ 0 keeps 3 mm above the region's contact level). Rod is the calibrated rod criterion (< 0 is a predicted hit).

| move | head slack full / causal | rod full / causal | modified full / causal | y amplitude | velocity corr. |
|---|---|---|---|---|---|
| helpful1 | +0.05 / +0.00 | +6.4 / +6.4 | 24 / 23 % | 1.00 / 0.96 | 0.97 / 0.92 |
| lonely1 | +0.12 / +0.15 | +7.6 / +7.8 | 37 / 35 % | 1.00 / 1.00 | 0.94 / 0.91 |
| fear1 | +0.26 / +0.01 | +4.8 / +4.8 | 30 / 36 % | 1.00 / 0.97 | 0.98 / 0.85 |
| headbanger_combo | +1.98 / +1.15 | +15.6 / +14.6 | 82 / 74 % | – | 0.94 / 0.94 |
| dance2 | +0.08 / +0.00 | +1.7 / +2.3 | 33 / 39 % | 1.00 / 0.99 | 0.94 / 0.92 |
| dance3 | +0.28 / +0.04 | +2.1 / +2.6 | 24 / 28 % | 1.00 / 0.99 | 0.89 / 0.95 |
| side_to_side_sway | +10.8 / +10.6 | +3.2 / +2.4 | 72 / 58 % | 0.89 / 0.93 | 0.99 / 0.99 |
| dying1 | +0.18 / +0.00 | +0.7 / +1.4 | 87 / 86 % | 0.89 / 0.83 | 0.66 / 0.48 |
| side_peekaboo | +0.04 / −0.00 | +7.7 / +9.4 | 62 / 78 % | 1.00 / 0.85 | 0.85 / 0.29 |
| waiting, mini-deep-sleep (G6) | same as full | | 2 / 2 % | | |
| 10 typical moves | same as full (≥ +0.2) | ≥ +0.5 | 0–31 / 0–31 % | 1.00 / ≥ 0.95 | ≥ 0.71 |

All labelled contacts are cleared in both modes. Over the library (107 moves, `results/v2_native_eval_library.txt`), causal mode also clears every predicted head and rod contact: min head slack −0.01 mm, min rod criterion +0.10 mm. It modifies 22.0 % of ticks against 19.7 % for full mode, with a mean velocity correlation of 0.83 against 0.88.

Where causal is worse, and why:

- **Late, larger corrections.** Without the request ahead, a correction starts only when the extrapolated request or its prediction shows the violation, at most 140 ms ahead. It arrives later and is larger. fear1: max deviation 9.7 against 3.4 mm, velocity correlation 0.85 against 0.98. dying1: y amplitude 0.83 against 0.89, velocity correlation 0.48 against 0.66.
- **Changes on clear typical moves.** Constant-velocity extrapolation overshoots at reversals and finds violations the request never reaches. The typical moves then change slightly where full mode leaves them alone: cheerful1 31 % of ticks (full 9 %), curious1 4 % (full 0 %, up to 7.7 mm, rod rule), yeah_nod 8 % (≤ 0.5 mm).
- **The budget.** side_peekaboo keeps the head along the rim for seconds. A gate evaluation there costs about 250 GJK calls, because a rim60 + exact-hull query near the rim takes 11–15 GJK calls and the gate queries 8 predicted poses. The 600-query cap runs out on 643 ticks, the output holds and then catches up: velocity correlation 0.29 against 0.85, y amplitude 0.85.
- **Less conservative.** side_to_side_sway is less conservative causally (rod gate −0.01 against +0.28, 58 % against 72 % of ticks) because each tick adds only one predicted correction.

**Cost per tick on the Mac** (M2 Pro, single process, Python call included, µs p50 / p99 / max; labelled and typical moves, 8,807 ticks; library in brackets):

| class | causal | full mode, gate only |
|---|---|---|
| ordinary | 400 / 1,139 / 2,131 (378 / 1,667 / 2,343) | 717 / 993 / 1,604 |
| shaped | 679 / 2,222 / 2,669 | 737 / 1,232 / 1,931 |
| projected | 1,716 / 2,583 / 2,990 | 7,315 / 25,229 / 52,791 |
| bisected | 1,802 / 3,135 / 3,204 | 1,307 / 7,569 / 9,961 |
| held | 2,406 / 2,800 / 2,918 | 647 / 687 / 690 |
| allowed (G6) | 222 / 1,074 / 1,144 | 343 / 1,369 / 1,432 |
| all | 538 / 2,577 / 3,204 (457 / 2,596 / 5,982) | 721 / 10,868 / 52,791 |

The full mode's shaping adds about 110 µs per tick (median per move). It runs once per move, 4 s for these 21 moves.

**The target of causal p99 ≤ 1 ms is not met:** p99 is 2.6 ms and the worst tick 6 ms. Lowering the cap to 150 queries brings p99 to 1.05 ms, and fidelity collapses (`results/v2_native_eval_cap150.txt`):

- side_peekaboo: y amplitude near 0, velocity correlation about 0.06;
- dying1: velocity correlation about 0.04;
- the retract poses are held up again.

The cost is in the geometry, not in the port: about 5 µs per GJK call, 11–15 calls per query near the rim, and 8 predicted poses per gate evaluation. A smaller budget would need a cheaper head/shell query for the predicted poses, for example a coarser hull with its error added to the bias, or a distance field.

**CM4: an estimate, not measured.** The A1b ratio is about 5–10× the Mac. On that basis, causal p50 would be about 2.5–5 ms and p99 about 13–26 ms, against a 20 ms control tick. That is too slow at the 10× end. On the robot, the hook needs a measured CM4 budget (cap and deadline) first.

**A gap found in v2 itself, in both modes and in Python too.** The gate checks the lag-model prediction over 140 ms plus the steady state. The fitted second-order lag peaks at about 0.2–0.25 s, which is after that horizon. A pose accepted at slack ≥ 0 can therefore re-evaluate to a negative slack while it is being held. The "from inside, no decrease" floor then follows it down, by about 0.2 mm per step. In the daemon simulation this took dying1+wobble to a predicted −1.5 mm (docs/daemon_integration.md). A 0.3 s horizon does not fix it in causal mode within budget: dying1 −1.1 mm.

## Limits

- **One unit, one session.** The biases and the 4.4 mm rod radius are fitted on the labels they reproduce, so nothing here is held out. The next filtered session is the test.
- **The tracking model.** It was fitted at 1× on dying1 and headbanger_combo. Predicted contacts are only as good as this model: it does not predict the measured rod position of curious1, and it reads +2.7 mm on fear1's measured contact.
- **Look-ahead and the original reference.** Shaping uses the whole move. A live version needs the request 140 ms ahead, plus the prediction state. The "original" in the deviation numbers is the effective request: joint-saturated, with unreachable frames held in the body frame.
- **Rod-rod and horns** are not checked. The rods come no closer than 1.5 mm to each other, and the horns stay at least 4.9 mm from the shell (docs/stewart_rods.md).
- **G6 has no hardware tuning.** Its limits (5 mm, 4/s, 3 mm/s creep, 10 mm/s tangential) are prototype values that have not been measured on the robot.
