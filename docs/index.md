---
okf_version: "0.2"
---

# Reachy Mini head/shell collision study

How to keep a Reachy Mini's head and Stewart rods off its shell while every animation stays
expressive: the problem, the methods tried, the measurements on one robot. Start with the
[vision](vision.md); the [README](../README.md) has the results, and [experiments/](../experiments/README.md) the
scripts, the committed results and how to reproduce each of them.

# Start here

* [vision](vision.md) - The goal (safe and expressive animations), the three integration steps and the guiding principle.
* [plan](plan.md) - Roadmap v4: status per ticket, goals, safety rules for physical tests, where the filter sits.
* [decisions](decisions/index.md) - Decision records: GJK on convex pieces, filter modes, lag prediction, rods, integration, failure modes, CM4 budget, Rust-first core.
* [log](log.md) - The lab notebook: dated entries, newest first, with the reasoning, the state of play and the changes to the docs.

# Experiments

* [experiments](../experiments/README.md) - One folder per study question, with its scripts, results and README; the reproduce runner; the inputs not published.
* [01 envelopes](../experiments/01_envelopes/README.md) - Tables, proxy, tilt cone, plane filter and GJK against the mesh ground truth and the 13 labelled runs (rejected candidates kept).
* [02 convex geometry](../experiments/02_convex_geometry/README.md) - Pollen's coarse meshes against the visual meshes, and the refined rim60 pieces.
* [03 lag tracking](../experiments/03_lag_tracking/README.md) - How the head lags its targets: per-motor and coupled tracking models.
* [04 Target clearance](../experiments/04_filter_v1/README.md) - The reference per-tick filter (B2a) on the labelled runs and the library.
* [05 Predictive clearance](../experiments/05_filter_v2/README.md) - Prediction, look-ahead, regional head rule: calibration and evaluation.
* [06 rods](../experiments/06_rods/README.md) - Stewart rods and horns against the lip, the approach-speed rule, the shocks.
* [07 trajectory optimisation](../experiments/07_trajectory_optimisation/README.md) - Whole-move correction of known moves.
* [08 native cost](../experiments/08_native_cost/README.md) - The Rust port: parity, cascade, cost on the Mac and the CM4.
* [09 daemon hook](../experiments/09_daemon_hook/README.md) - The hook in Pollen's daemon, run in its mockup simulation; the patches.
* [10 parity with the package](../experiments/10_parity_safeshell/README.md) - reachy-mini-safeshell's Rust Predictive clearance against this study's Python version.
* [11 stock meshes](../experiments/11_stock_meshes/README.md) - Pollen's fine collision meshes against rim60, offline and on the robot.
* [13 slow contact](../experiments/13_slow_contact/README.md) - How slow a contact must be to be accepted, from the owner's labels, and the rule chosen (in progress).

# Methods

* [reference filter (B2a)](filter_b2a.md) - The first per-tick filter: safety slack, projection, one acceptance gate, fail-safe enforce mode.
* [Predictive clearance](filter_v2.md) - Prediction of the measured pose, look-ahead shaping, regional margins, rods, retract poses, native port and CM4 cost.
* [Stewart rods](stewart_rods.md) - Rods and motor horns against the shell lip: model, retests and the approach-speed rule.
* [whole-move optimisation](trajectory_optimisation.md) - The tracking (lag) model and offline correction of known moves.
* [animation checker](animation_checker.md) - `reachy-collision-check`: risky frames of a move and a proposed fix.
* [future work](future_work.md) - Two-rate architecture: a safety tier and an interpolation tier.

# Integration

* [SafeShell daemon adapter](safeshell-daemon-adapter.md) - Rust adapter, proposed Pollen patches, fail-safe modes and CM4 timings.
* [SafeShell app test protocol](safeshell-app-e2e.md) - Operator checklist for validating the released package on a robot.
* [Python/Rust parity report](../experiments/10_parity_safeshell/results/parity_safeshell.txt) - Offline comparison on 45 moves ([experiment 10](../experiments/10_parity_safeshell/README.md)).
* [daemon integration](daemon_integration.md) - Where the hook goes in Pollen's daemon, live Predictive clearance (`v2-causal`), pipelined or not, simulation results.
* [review of integration options](review_integration_options.md) - App hook vs daemon, hold vs projection, path checks, and the plane-filter evaluation.
* [geometry diff](geometry_diff.md) - reachy_mini 1.15.1 and 1.16.0 have identical geometry and kinematics.

# Robot sessions

* [operator session 2026-12-17](operator_session_2026-12-17.md) - Manual inspections and before/after contact labels with Target clearance (v1).
* [live operator console](live_ui.md) - Play moves with or without the filter, limit sweeps, contact labelling.

# Upstream

* [upstream items](upstream/README.md) - What we plan to send to Pollen Robotics, and its state.
* [collision model report](upstream/collision_model_report.md) - Draft issue: Pollen's coarse collision meshes against the 1.15.1 visual meshes.
