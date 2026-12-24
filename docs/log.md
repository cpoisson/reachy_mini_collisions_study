---
type: Lab Notebook
title: "Log: the study's lab notebook"
description: "The study's journal, newest entry first: what was done, measured and decided on each day, what was open, and one dated line for each change to the docs."
tags: [notebook, journal, history, log]
---

# Log

The study's lab notebook, newest entry first: what was done, measured and decided, and what was open. Each day ends with the changes made to the docs. This file merges the former `dev_notes.md` (the notebook) and `log.md` (the docs changes). The roadmap and ticket states live in [plan.md](plan.md); decisions taken here are also recorded in [decisions/](decisions/index.md).

## 2026-12-24: present the study as independent research (#49)

- The README and linked docs now present the collision-avoidance findings and experiments for anyone working with Reachy Mini motion. The daemon hook remains a simulation prototype; no integration proposal is planned at this stage.

## 2026-12-23: SafeShell's current names (#78)

### Docs changes

- The scripts of experiments 10, 12 and 13 and the docs about the `reachy-mini-safeshell` package use its current names
  (`adjust`, Predictive and Target clearance, cpoisson/reachy-mini-safeshell#69); experiment 10 gives the package the
  study's rim60 pieces, which it no longer ships. The committed results are not rerun.

## 2026-12-23: the deck finished, its facts brought up to date (#77)

- The deck has no placeholder left. The box for animated clips is gone: the study has no published footage. The
  conclusion is a draft from the study's evidence, for the owner to edit. The kinetic-primitives slide becomes the next
  step, after "Available now".
- Facts the deck stated as current: SafeShell is public and on PyPI as 0.1.0a3, a pre-release, with `check`, `adjust`
  and `guard`, and a browser demo; a slow touch is decided by speed for every move (experiment 13); the daemon hook is
  on hold (DR-0010); the live filter still stutters slightly on `headbanger_combo`. Dated results are unchanged.

### Docs changes

- upstream/: the collision-mesh report (E5) is not planned any more: the coarse meshes affect only the MuJoCo simulation (#77).
- `presentation/index.html`, `presentation/README.md`; `AGENTS.md`, `pages.yml` and `tests.yml` no longer say CI is
  paid because the repository is private; the rule stays (#77).
- `presentation/`: the visible text of the deck in short, plain sentences, with one term for each thing (gap, touch,
  hit, move, before and live), in a separate commit; no fact or number changed (#77).

## 2026-12-23: a speed rule instead of the list of resting moves (#73)

- [Experiment 13](../experiments/13_slow_contact/README.md): approach speeds of 44 library moves and 169 recorded runs. The
  rule chosen is a step at 20 mm/s, for `protect` and live. A smooth ramp was set aside for its live cost.
- Offline, the 107 library moves: the resting moves come out as with the list, `wake-mini-up` now starts at rest, the
  others are unchanged in `protect`. Live, 2 s of slow targets end a fast approach, so `waiting` can follow another move.
- On the CM4, a live tick costs 8.8 ms at most (12.1 before). A head at rest now lifts off without delay.
- On the robot, the owner found the resting moves "perfect". Other moves still touch or jerk live
  (cpoisson/reachy-mini-safeshell#50).

## 2026-12-23: speed for SafeShell, force for the motors (#71)

- The owner decided that SafeShell limits speed only; a strong static press is handled first by motor control. Recorded in [DR-0012](decisions/0012-speed-not-force.md).
- Speeds computed from the recorded runs: the contacts he called gentle close in at 18 mm/s at most within 3 mm of the shell; the slowest original move he labelled a contact, `lonely1`, at 37 mm/s or more.
- Open: whether the daemon or the motors limit a sustained press.

## 2026-12-22: the rate `guard` assumes (cpoisson/reachy-mini-safeshell#33)

- A wrong `rate_hz` costs clearance in SafeShell's live filter: too low mainly the head, too high mainly the rods.
  50 Hz on a simulated 46 to 52 Hz loop is close to its correct rate, not perfect; given to steady 30 and 60 Hz loops
  it adds some predicted contacts, to a 100 Hz loop clearly more ([experiment 12](../experiments/12_guard_rate/README.md)).
- The filter on the time elapsed between calls failed the gate set before the runs: 30 new predicted contacts and 52
  resolved against a filter given the correct rate. Better on loops that change speed, pause or burst, worse at a steady
  30 and 100 Hz. Not adopted.
- **Decided by the owner.** `guard` defaults to 50 Hz and warns when the measured rate is more than about 10 % off;
  more precision was judged over-optimisation for an alpha ([DR-0013](decisions/0013-guard-defaults-to-50-hz.md)). This
  relaxes the rule set before the runs, which asked that a rate wrong by a factor of two be harmless.
- Offline only, predicted by the tracking model.

### Docs changes

- Experiment 12 and DR-0013 added and indexed; `experiments/README.md` and `reproduce.py` (the two report steps).

## 2026-12-22: the live filter judged by the Python reference (cpoisson/reachy-mini-safeshell#20)

- What `SafePoseFilter` sends for the 45 parity moves, judged with `predict_move` and coal: predicted contacts go from
  28/45 to 4/45 (three retract moves and `sweep_tilt_circle`), the same four on rim60
  ([experiment 10](../experiments/10_parity_safeshell/README.md)).
- Two faults found and fixed in the package's live filter: a tracking memory too short (0.6 s) and one slack floor shared by
  the head and the rods. The frozen Python filter has both.
- **Decided by the owner.** The four remaining contacts are accepted; the calibrated head rule is unchanged.

## 2026-12-22: SafeShell on Pollen's fine meshes (#67)

- **Decided by the owner** after comparing both shapes on the robot ("same behavior overall"): SafeShell uses the fine
  collision meshes shipped with `reachy_mini`, and rim60 stays the study's reference
  ([DR-0011](decisions/0011-pollen-fine-meshes-in-safeshell.md), [experiment 11](../experiments/11_stock_meshes/README.md)).
- Slight touches remain with both, accepted to keep the moves expressive (cpoisson/reachy-mini-safeshell#31).
- `pollen-fine` is added to the Python geometry profiles; the package's golden vectors are now computed on it.

## 2026-12-22: filter names, the rest of the docs (#60)

- The two modes of Predictive clearance are named **whole move known** (full) and **live** (causal) in
  `filter_v2.md`. The indexes, plan, integration docs, live UI guide and rods page use the filter names.

## 2026-12-22: Rust-first for the core (#62)

- **Decided by the owner.** Code that runs at playback or decides a safety verdict (clearance, tracking-model prediction, filters, checker, daemon hook) is written once, in Rust, in the `reachy-mini-safeshell` crate; the study calls it through the bindings. Python stays for fitting, the geometry build, plots, the live UI and the experiment scripts. Reason: filter v2 exists three times, and each change costs a port (#41, #44), a parity run and an explanation of the mismatches ([DR-0008](decisions/0008-rust-first-for-the-core.md)).
- **Reference.** The crate is the reference from now on and the Python filters are frozen: the robot sessions validated the trajectories played, not the language, and experiment 10 shows the same filter on both sides (verdicts identical on 45/45). A first version of DR-0008 kept Python as the reference until a robot session with the Rust filter; corrected the same day. Open: make `experiments/08_native_cost` depend on the package crate; the causal mode on the robot and the blind validation session (V3) remain, whichever implementation computes the moves.

### Docs changes

- DR-0008 added and indexed; the rule added to `AGENTS.md` (#62).

## 2026-12-21: filter names (#58)

- The operator UI, guide and presentation use **Target clearance**, **Predictive clearance** and
  **Whole-move optimisation**. Versioned code identifiers and the historical experiment records are unchanged.

## 2026-12-21: compute in the shipped Rust, p99 first (operator decisions)

- **Decided (operator), recorded as [DR-0009](decisions/0009-compute-in-rust-p99-first.md).** Rust is what ships: compute is measured and optimised in the package's Rust filter, the study's Python is the prototype. P0: the contributors to the p99 per tick (cpoisson/reachy-mini-safeshell#11). P1: the rest, including the rod test (cpoisson/reachy-mini-safeshell#12). No pass/fail threshold until Pollen's requirements are known: the better option wins, p99 on the CM4 first, and an option that adds a predicted contact loses. On moves where the rods limit the head, a loss of motion is accepted.
- **The 5 ms target.** It comes from DR-0007 ("the control loop can give the filter about 5 ms of its 20 ms tick"), with no measurement behind it. In the app, the limit is the app's own loop (16.7 ms at 60 Hz) and the CPU it shares with the daemon on a Wireless; in the daemon, it is the daemon's own time per tick, not yet measured on the CM4.
- **Consequence for #56.** The verdict on the smooth rod-lip model stays "not kept" on the evidence so far, but its compute gain is now to be measured in the package's Rust on the CM4 (#12) before a final decision. Still open: the predicted rod contact on go_away1 with the model, the labelled robot runs (`logs/ui`), and the operator's check of the true-scale cuts.
- **Measurement conditions** for every CM4 comparison: filter pinned to one core, fixed CPU governor, clock and temperature recorded, at least 3 runs with the spread, a fresh baseline on `main` first; daemon stopped, daemon running with motors on and the robot idle, and one run with a real app.

### Docs changes

- `decisions/0009-compute-in-rust-p99-first.md` and `decisions/index.md`: DR-0009. `experiments/06_rods/README.md`: the next step for the model (#56).

## 2026-12-20: the upper lip of the shell, and a smooth model of it against the table (#56)

- **Why.** The rod test is the largest share of the causal filter's time on the Mac (33 %). #56 proposes to replace its point table (360 azimuths × 26 rows) by a smooth model: a periodic B-spline lip and a ruled wall, the distance being a 1-D minimisation over azimuth. Before building it, `experiments/06_rods/lip_check.py` reads Pollen's visual mesh to see what shape the model needs. One shell, the robot not moved.
- **Found.** Per 0.5° of azimuth, the point of the shell closest to the axis within 30 mm of the crest is always on the top edge, 0.9 to 4.4 mm below the crest, and the table's row 0 is that point at every degree. Its radius r(θ) is smooth; its height jumps by 1 to 4 mm, because the top of the inner face is near vertical over 1 to 4 mm and the innermost point moves between facets. The lip must be a profile, not a point. One straight line per azimuth misses the wall by up to 1.42 mm (median 0.68), up to 0.55 mm on the outer, optimistic side: the profile needs 2 segments.
- **Decided (operator).** Only the geometry changes. The rod rule (the margin from the approach speed, the per-rod settings) stays as it is; the goal is no contact. The model is built in Python behind an option, the table stays the default, and the evaluation against the table decides.
- **For the operator.** `results/lip_check/sections_1to1.pdf` has the eight cuts at true scale, to hold against the physical shell (print at 100 %).
- **The model, built and evaluated against the table** (`reachy_collision/rod_lip.py`, `RodLip(geometry="spline")`, Python only, the table still the default; `experiments/06_rods/lip_model_eval.py`). A 2-segment profile per azimuth (the near-vertical top of the inner face down to a knee, then the wall), its parameters periodic cubic B-splines, the distance a minimum over the ±8° window of exact segment-segment distances, the largest fit error (0.30 mm) subtracted everywhere. Where a value can bind, the model never exceeds the table (cascade rod values). But it sits 0.42 mm below the table at the median, mostly at the back lip, and with the rule unchanged filter v2 pays for it: a predicted rod contact it cannot clear on go_away1, the mean velocity correlation of the modified library moves 0.901 → 0.872, seven moves losing more than 0.05 (go_away1, reprimand2, calming1, boredom2, chin_lead, dying1, jackson_square), held ticks 317 → 570. A uniform 0.25 mm margin on the table costs much less on the same moves. Subtracting each azimuth's own fit error does no better. Not measured: the labelled robot runs (`logs/ui` absent on that machine) and the native cost (the Python model is 3.6× slower per call than the table, which says nothing about Rust).
- **Verdict: the change is not kept**, the port to Rust is not started; the table stays. Details and figures in `experiments/06_rods/README.md`.

### Docs changes

- `experiments/06_rods/README.md`: the lip check, the model and its evaluation against the table; `experiments/reproduce.py`: their steps (#56).

## 2026-12-18, late night: the repository by study question (#51)

- **Layout.** Every result now sits next to the script that produced it, in `experiments/NN_<question>/` (01 envelopes to 10 parity with the package), each with a README: question, command, runtime, inputs, outputs, conclusion and the decision record. The rejected experiments (tables, cone, plane, proxy) stay: they explain the method. The operator and safety tooling moved to `robot/` (`python -m robot.stop_now`, ...), the Pollen-derived meshes to `assets/meshes/` with their own licence notice, the Rust crate to `experiments/08_native_cost/` and the daemon patches to `experiments/09_daemon_hook/upstream/`. The study's copy of the `reachy-mini-safeshell` package is gone: the package has its own repository.
- **Reproducibility.** A locked environment (`requirements.lock`, Python 3.12, reachy_mini 1.15.1) and `python -m experiments.reproduce`, which reruns the offline experiments in a copy of the checkout and compares their outputs with the committed results. CI runs the fast set and checks the links of the docs and the deck. What reproduced and what did not is in [experiments/README.md](../experiments/README.md).
- **Inputs not published.** The live UI logs (`logs/ui`), the shock recordings (`data/shocks`, `data/shocks_noimu`) and the live contact labels (`data/labels_live.jsonl`) stay out of git; the results computed from them are marked as such.

### Docs changes

- `log.md` merges `dev_notes.md` (the notebook) and the former `log.md`; `index.md` lists the experiments; the README, the deck and every doc point to the new paths (#51).
- `safeshell-daemon-adapter.md` and `safeshell-app-e2e.md` from #52 kept in `docs/`, with their links to the daemon patches and the parity report moved to the new paths (#51).
- DR-0010 (#20): defer daemon deployment after the CM4 timing and offline late/gap replay; keep app-side integration as the current path.

## 2026-12-18: integration merged, native v2 measured on the CM4

- **Rod cascade merged (PR #37):** 61 % of rod values settle without the exact search (0 violations on 698,874), outputs bit-identical to before. Measured on the CM4 on a standalone bench **beside an idle daemon (motors on)**: labelled p50/p99/max 1.6/6.8/10.6 ms, library 1.4/6.1/13.6 ms (experiments/08_native_cost/results/v2_native_cm4_rodcascade.txt). Inline, it fits the 20 ms tick but misses the 5 ms target. The opt-in pipelined hook (`SAFESHELL_PIPELINE=1`, worker thread one tick behind, +20 ms latency) costs the control loop 22–33 µs in the Mac sim. It is not yet measured inside the daemon on the CM4: that needs the patched daemon installed on the robot.

- **PR #36 merged** (closes #34): the safeshell package, the daemon hook patch, native v2 with the head cascade, five enforce-mode fail-safe fixes, the 320 ms horizon tail check and `safeshell-bench`.
- **CM4, measured** (daemon backend stopped): causal p99 went from 13.9 to 6.9 ms with the head cascade (library p99 9.3, max 14 ms). The target is 5 ms. The geometry build takes 37 s on first run.
- **What's left is rods and FK, not head GJK:** rod-lip search 33 %, regional GJK 26 %, FK 23 %, about 270 IK per ordinary tick. Next: a conservative rod cascade, then fewer IK, then pipelining one tick ahead (+20 ms) if needed (#29, branch perf/29-rod-cascade).
- **Options ruled out:** query caps (they destroy side_peekaboo and dying1), hold extrapolation (−0.5 mm head slack), a coarser horizon tail (reopens the gap), FK caching (no gain, and it flips a decision).

### Docs changes

- Brought over SafeShell's daemon adapter guide, app test protocol and raw CM4 benchmark; linked the existing Python/Rust parity report (#51).
- Pre-publication review fixes (#49): `plan.md` (filter v2 played on the robot, ticket V3 "validation before claims", E5 and D1b/D1d wording), `daemon_integration.md` and DR-0007 (CM4 figures from a standalone bench beside an idle daemon), `filter_v2.md` and `operator_session_2026-12-17.md` (neutral wording on the coarse meshes, no agent voice), `dev_notes.md` (CM4 wording).
- docs/ becomes an OKF v0.2 bundle (#35): `index.md`, this log, and decision records DR-0001 to DR-0007 in `decisions/`, drawn from the lab notebook and the plan. The README is rewritten for public readers; `AGENTS.md`, `CHANGELOG.md` (study 1.0.0) and `CITATION.cff` are added.
- `vision.md`: the study's vision.
- `stewart_rods.md`, `dev_notes.md`: sway retest after the rod 5 rule, per-side margins (#30).
- `filter_v2.md`, `dev_notes.md`: CM4 timings after the rod cascade with the daemon running, pipelined hook (#29, #37).
- `dev_notes.md`, `plan.md`, `daemon_integration.md`: integration of native v2, the daemon hook and the package merged (#34, #36).
- `live_ui.md`: limit sweeps. `plan.md`: tickets A3c, B4, C4, E1b, M1, I1. Operator retests of the rod approach-speed rule.

## 2026-12-17, late night: rods, approach-speed cap

- **Retest at 23:25** (first speed criterion): dance2 way better but rods slightly, side_to_side_sway still on both sides, dance3 only rods slightly at the back.
- **The prediction erred on speed, not distance.** Distances were within −1.3 to +0.7 mm. At the closest point, the robot approached 1.6–3× faster than predicted. The shaping had slowed the predicted approach only at the closest point, and the real head kept its momentum. The margin of 0.29 mm was tuned to the edge.
- **New rule:** no fast rod near the lip. Need c ≥ min(8 mm, 0.15 s × (v − 20 mm/s)) + 0.3 mm. All hits approach at ≥ 90 mm/s predicted and all no-hits at ≤ 29. The calibrated form (0.1 s) separates 20 hit runs from 30 clear runs, with label margins of 1.06 and 0.46 mm.
- **Rejected:**
  - a static 1.5–2 mm rod margin on predicted poses, because curious1 reads 0.47 mm and its prediction is up to 4 mm off;
  - an extra y-amplitude correction, because the refitted model already predicts ±43 mm.
- **Cost:** side_to_side_sway y amplitude 0.89; dance3 velocity correlation 0.85; the typical moves are unchanged.
- **Next:** the operator's retest of the three moves, and the 2-minute manual rod check.

## 2026-12-17, night: the rods, recalibrated on the measured retest

- **Ground truth.** The v2 retest logs hold the measured poses and joints, so the rods were placed where the robot really put them (`experiments/06_rods/rod_retest.py`).
  - dance2: rod 3 touches on the crest of the back-left lip, mid-shaft, centre-line 2.1 mm (original) and 2.45 mm (v2).
  - side_to_side_sway: rods 2 and 5 touch the side crests at head y ±43 mm (3.1 / 3.3 mm).
- **The geometry was right.** The lip test agrees with the mesh within 0.06 mm. The measured joints give the same rods as the IK, and no socket or wall below the lip is involved.
- **The tracking model was wrong for these strokes.** It was fitted on dying1 and headbanger_combo only, and predicted the rods 0.6–4 mm too optimistically: sway predicted ±38–40 mm, measured ±43. On dance2, v2 moved the target 3 mm and the measured peak 0.4 mm.
- **Speed, not distance.** curious1 (no hit) comes closer than dance2 under v2 (hit), but slowly: 27 mm/s against 146. Every labelled hit approaches at ≥ 109 mm/s and every no-hit at ≤ 29. The labels are impacts.
- **Change.**
  - Rod channel: tracking model refitted on 150 runs (`experiments/06_rods/results/overshoot_model_rods.json`), and a velocity-damper criterion c < τ·v (τ = 37.5 ms calibrated, 55 ms in the filter, capped at 4.5 mm, margin 0.25 mm).
  - Head channel: unchanged.
  - The criterion reproduces all 48 labelled runs, but with only 0.29 mm of label margin on predicted poses.
- **Open.**
  - The static term is 0, which means slow rod grazes are allowed. The 2-minute manual rod check ([stewart_rods.md](stewart_rods.md#manual-rod-check-2-minutes)) should measure whether the real lip sits where the mesh says.
  - helpful1 (head, right cheek with base rotation) is untouched by this change.
  - go_away1 still reads −0.0 mm on the rods. calming1 is pinned on the back lip (velocity correlation 0.10).

## 2026-12-17, night: native v2, limit sweeps, handoff before context compaction

- **Limit sweeps** are in the live UI (#31, main 031e0d2): six slow sweeps along the limit, filtered v2/v1 only, with per-segment status and a predicted-vs-measured report. Offline, the head stays at about 6 mm or more; the rods ride about 0.3 mm from the lip on the lateral and backward sweeps. **Waiting for the operator's visual check.**
- **Filter v2 in Rust** (#29, branch `native-v2` 07151e0, pushed, not merged; includes the e1-daemon-hook merge):
  - **Full mode (known trajectories):** 34/39 moves identical to Python within 0.1 mm / 0.1°, verdicts identical on all 39. The divergent ones are chaotic in Python too: a 1 nm input change moves them as much.
  - **Causal mode (daemon hook, no future):** clears every labelled contact and predicts no library contact. Without look-ahead it costs fidelity: 22 % of ticks modified against 19.7 %, velocity correlation 0.83 against 0.88. side_peekaboo collapses (y amplitude 0.29) when the per-tick query cap runs out along the rim.
  - **Cost is the blocker:** causal p99 is 2.6 ms on the Mac. Estimated at 13–26 ms on the CM4, it does not fit a 20 ms tick. The cost is the geometry: 11–15 GJK calls per rim60 query near the rim, times 8 predicted poses per gate check. Next: cheaper near-rim geometry (broad phase per piece, fewer pieces, a coarser hull for the gate), reuse queries across predicted poses, then **measure on the CM4** (A6).
  - **Gap in v2 itself (Python too):** the gate looks 140 ms ahead, but the fitted lag peaks at about 0.2–0.25 s, so a held pose can drift slightly below zero slack (−1.5 mm predicted on dying1 + wobble in the sim). A 0.3 s horizon did not fix it; this needs a real fix.
  - **Daemon sim with v2-causal (1.16.0 mockup):** loop rate and jitter are unchanged. Clearance goes from −44.9 to +6.2 mm on dying1 + wobble, and from −4.1 to +7.0 mm on the stream with offsets. The hook takes 3.3–4.4 ms per tick at the median on the Mac.
  - **Shared config** `reachy_collision/filter_v2_config.json`: per-region head biases, per-rod parameters (rods 3/4/5 separately), lag models and release floor, read by Python and Rust. Ready for the B4 per-side tuning; nothing tuned yet.
- **Branches not yet on main:** `d1-package` (v0.1 package), `e1-daemon-hook` (daemon patch), `native-v2` (contains e1). Merging them is I1 (#34).
- **Open, by priority:**
  1. Operator: visual check of the limit sweeps.
  2. B4 (#30): per-side tuning in the shared config (rod 5 right, back rods 3/4, front-left head bias), then retest sway / dance2 / dance3.
  3. I1 (#34): merge the three branches.
  4. Native v2 cost and the lag-horizon gap, then the CM4 timing.
  5. fish-os public join (#35), the reachy-mini-safeshell TestPyPI release (#25–#28), the Pollen report and licence.

## 2026-12-17, late evening: rods

- **The rod approach-speed rule fixed most rod contacts.** side_to_side_sway still grazes slightly on the robot's right side (rod 5 side). dance3 grazes slightly with the robot's left cheek: a head contact, in the front-left region. dance2 grazes very slightly with a rod towards the back (back lip, rods 3/4).
- **Both are light and one-sided,** which suggests regional or per-rod asymmetry, not a model error. The next tuning is per side: the rod 5 margin, the back rods (3/4), and the front-left head bias. Parameters only, so that the native port (in progress) can take them as config.

## 2026-12-17, evening: filter v2 on the robot

- **Fixed:** lonely1, fear1, headbanger_combo. mini-deep-sleep perfect; waiting almost perfect, with a slight tremor going down (the gentle-approach speed limit probably chatters near the shell).
- **Still failing:**
  - helpful1: corner of the right cheek on the second movement, while the base rotates. Suspects: body-yaw prediction during fast base rotation; front-right bias still too small.
  - dance2 and side_to_side_sway: the rods still hit. The rim-crossing rod model with a 4.4 mm effective radius is not conservative enough on the robot; it needs a hand check of the real rod/lip contact (S1) and recalibration.
- **dying1:** set aside for a next-level improvement. The optimised version still grazes slightly. Its end should rest down "as if dead", but the optimiser holds it off the shell, the same issue the retract poses had before G6. Treat its final rest as a retract pose with the gentle approach.
- **Optimiser, for reference:** per-motor lag model fitted on the 1× logs; a smooth B-spline correction per head axis over the whole move; the cost keeps pose, velocity profile and peak timing; constraints are clearance ≥ 3 mm on the predicted measured pose (rim60, head only, rods not included), joint limits and speed caps; L-BFGS with penalties.

## 2026-12-17, end of day

### Where we are

Nothing is running: no agent, the live UI is stopped, and the robot is in use by another app. Everything below is on `main`.

**Ready but not yet tried on the robot**
- **Filter v2** ([filter_v2.md](filter_v2.md)), the default "Filtered (v2)" on the live UI simple page:
  - **Geometry:** rim60 plus the exact head hull.
  - **Head margin per region:** 3 mm plus a bias of 2.6–6.7 mm.
  - **Rods** as a cheap second step: the rod crossing the rim plane and the inner wall down to 25 mm, with an effective radius of 4.4 mm.
  - **Prediction:** the per-motor lag model gives look-ahead on predicted measured poses.
  - **Retract poses:** allowed, with the gentle approach (≤ 6 mm/s).
  - **y amplitude:** kept where possible.
  - **Implementation:** Python, precomputed at UI start-up (1–2 min).
- **Predicted v2 results:**
  - every labelled residual contact under v1 is cleared: helpful1, lonely1, fear1, headbanger_combo, irritated2, dance2, side_to_side_sway;
  - y amplitude goes from 0.60 to 0.89 on dying1 and from 0.81 to 1.00 on side_peekaboo;
  - waiting and mini-deep-sleep go down slowly and stay down (2 % of ticks modified, against 100 % with v1);
  - 18.7 % of library ticks are modified, against 26.3 % with v1.
- **Caveat:** the regional head bias was tuned on the same moves that touched under v1, so the offline check is partly circular. Only a robot session tests it.
- **Side effects:**
  - calming1 is pinned on the back lip by its rods (velocity correlation 0.05);
  - dying1's roll range grows 1.19×;
  - cheerful1 and welcoming2 change by up to 4 mm / 9°, only on frames the IK cannot reach.
- **Optimised versions of dying1 and headbanger_combo** ([trajectory_optimisation.md](trajectory_optimisation.md)): whole-move optimisation with the lag model, giving dying1 a velocity correlation of 0.92 and amplitudes of 0.83–0.99. The predicted minimum is optimistic by 1.2–3.8 mm, and a 6 mm margin is an option. Not played yet.

**Tried on the robot today** (operator session, [operator_session_2026-12-17.md](operator_session_2026-12-17.md))
- **Filter v1** (pollen-coarse 8 mm, per tick, at 1×):
  - removes or reduces most contacts and leaves typical moves unchanged;
  - still touches on fear1 (hard, back), headbanger_combo (clack), helpful1 (right cheek, not acceptable), lonely1 (bottom right cheek, front), and dance2 (mostly a rod);
  - loses y amplitude on dying1 and side_peekaboo;
  - breaks the retract poses (waiting, mini-deep-sleep).
- **Contact detection from the IMU (~80 Hz) and the robot mic:** not conclusive, since motion and motor noise dominate. The next candidate is the motor tracking error.

### What we learned today

- **Lag more than overshoot.** The robot lags its targets: motor dead time is 20–48 ms and the body's is 57 ms, with step overshoot of only about 1 %. A filter that checks only commanded targets is late at 1×. Prediction over a short horizon fixes most of it.
- **The rods are real.** The Stewart rods hit the shell: on side_to_side_sway on both sides, and on dance2. A cheap rim-crossing test matches the full capsule model.
- **The coarse blocks are optimistic at the front-right,** which explains the right-cheek contacts (helpful1, lonely1). They are too conservative in the rest region.
- **Horns sit on their stops.** Pollen's joint limits are the horn-on-tricap angles; within 3° of a limit a horn is 0–0.3 mm from the tricap.
- **Per-tick filtering costs expressiveness:** it reacts late and catches up slowly. Whole-move optimisation keeps rhythm and peaks, so it is the better tool for known animations. The per-tick filter remains the safety net for live offsets (tracking, wobble).

### Reference cases to keep

waiting and mini-deep-sleep (retract), side_to_side_sway (rods), fear1 (lag), helpful1 and lonely1 (front-right cheek), dying1 and side_peekaboo (y expressiveness).

### Fixes made on the real robot (safety tooling and live UI)

The daemon's float32 pose needs a 1e-3 orthonormality tolerance. Telemetry runs at 48.8 Hz, so the minimum is 40 Hz. The arrival gate is 8 mm / 6° with antennas ignored. Ack timeouts are 150–300 ms. The robot is reached by IP, not mDNS. Return to neutral and back-off work from contact. Antennas return to rest. TTS is off by default.

### Next

1. **Robot session (operator):** restart the UI, replay the v1 residual cases with v2 (helpful1, lonely1, fear1, headbanger_combo, dance2, side_to_side_sway, waiting, mini-deep-sleep), and compare dying1 optimised against v2.
2. **Port v2 to Rust** (prediction, look-ahead, rod step) for real-time use in the daemon. Measure the CM4 cost (A6).
3. **S1:** hand-guided contacts, and check rods 3/4 against the back lip. Decide on a 2–3° joint margin from the URDF limits.
4. **Contact detection:** try the motor tracking error as an automatic contact signal.
5. **Python package for apps (D1a–D1d):** `reachy-mini-safeshell` on PyPI after the v2 retest; code only, collision pieces regenerated from the `reachy_mini` meshes; pilot in santa_factory on a branch.
6. **fish-os (public variant)** before going public (#35): AGENTS.md block, docs as an OKF bundle, branch/PR workflow.
7. **Upstream and publication:** confirm the meshes licence with Pollen (CC BY-SA-NC version), then send the collision-model report (E5) and make the repo public.

### Docs changes, 2026-12-17

- `stewart_rods.md`: rods recalibrated on the measured retest poses, then the approach-speed cap near the lip.
- `filter_v2.md`: filter v2 (rim60, rods, lag prediction, regional margins, gentle retract approach); operator retest results.
- `operator_session_2026-12-17.md`: manual inspections and contact labels.
- `trajectory_optimisation.md`: tracking model and optimised dying1 and headbanger_combo.
- `live_ui.md`: the live operator console and its simple page.
- `plan.md`: v3 then v4, status section, S0, G6, package tickets D1a–D1d; attribution to Pollen.
- `filter_b2a.md`, `geometry_diff.md`, `animation_checker.md`, `upstream/`: core library, reference filter, checker and the draft report to Pollen.
- `review_integration_options.md`, `future_work.md`: plane-filter review and two-rate architecture.
- `dev_notes.md`: the lab notebook starts.
