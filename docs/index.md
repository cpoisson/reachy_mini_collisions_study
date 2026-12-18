---
okf_version: "0.2"
---

# Reachy Mini head/shell collision study

How to keep a Reachy Mini's head and Stewart rods off its shell while every animation stays
expressive: the problem, the methods tried, the measurements on one robot. Start with the
[vision](vision.md); the [README](../README.md) has the results and how to reproduce them.

# Start here

* [vision](vision.md) - The goal (safe and expressive animations), the three integration steps and the guiding principle.
* [plan](plan.md) - Roadmap v4: status per ticket, goals, safety rules for physical tests, where the filter sits.
* [decisions](decisions/index.md) - Decision records: GJK on convex pieces, filter modes, lag prediction, rods, integration, failure modes, CM4 budget.
* [dev notes](dev_notes.md) - The lab notebook: dated entries, newest first, with the reasoning and the state of play.

# Methods

* [reference filter (B2a)](filter_b2a.md) - The first per-tick filter: safety slack, projection, one acceptance gate, fail-safe enforce mode.
* [filter v2](filter_v2.md) - Prediction of the measured pose, look-ahead shaping, regional margins, rods, retract poses, native port and CM4 cost.
* [Stewart rods](stewart_rods.md) - Rods and motor horns against the shell lip: model, retests and the approach-speed rule.
* [whole-move optimisation](trajectory_optimisation.md) - The tracking (lag) model and offline correction of known moves.
* [animation checker](animation_checker.md) - `reachy-collision-check`: risky frames of a move and a proposed fix.
* [future work](future_work.md) - Two-rate architecture: a safety tier and an interpolation tier.

# Integration

* [SafeShell daemon adapter](safeshell-daemon-adapter.md) - Rust adapter, proposed Pollen patches, fail-safe modes and CM4 timings.
* [SafeShell app test protocol](safeshell-app-e2e.md) - Operator checklist for validating the released package on a robot.
* [Python/Rust parity report](../results/parity_safeshell.txt) - Offline comparison on 45 moves.
* [daemon integration](daemon_integration.md) - Where the hook goes in Pollen's daemon, the v2-causal and pipelined modes, simulation results.
* [review of integration options](review_integration_options.md) - App hook vs daemon, hold vs projection, path checks, and the plane-filter evaluation.
* [geometry diff](geometry_diff.md) - reachy_mini 1.15.1 and 1.16.0 have identical geometry and kinematics.

# Robot sessions

* [operator session 2026-12-17](operator_session_2026-12-17.md) - Manual inspections and before/after contact labels with filter v1.
* [live operator console](live_ui.md) - Play moves with or without the filter, limit sweeps, contact labelling.

# Upstream

* [upstream items](upstream/README.md) - What we plan to send to Pollen Robotics, and its state.
* [collision model report](upstream/collision_model_report.md) - Draft issue: Pollen's coarse collision meshes against the 1.15.1 visual meshes.

# Update log

* [log](log.md) - One dated line per docs change.
