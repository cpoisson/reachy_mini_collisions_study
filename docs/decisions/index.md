# Decisions

Decision records (MADR 4 minimal, with a one-sentence Y-statement in `description`). Numbered, never rewritten once accepted: a change is a new record.
The reasoning behind each one is in the [lab notebook](../log.md).

* [DR-0001](0001-gjk-on-convex-pieces.md) - Check clearance with GJK on convex pieces, not a lookup table, a tilt cone or a plane.
* [DR-0002](0002-per-tick-filter-and-whole-move-optimisation.md) - Correct known moves as a whole; keep the per-tick filter as the live safety net.
* [DR-0003](0003-predict-the-lag.md) - Check the pose the robot will reach, predicted with a lag model.
* [DR-0004](0004-rods-as-a-second-step.md) - Check the Stewart rods as a cheap second step, with an approach-speed rule near the lip.
* [DR-0005](0005-integration-positions.md) - Integrate at three positions: in the app, in the daemon before IK, before the motors.
* [DR-0006](0006-enforce-fail-safe-log-fail-open.md) - Enforce mode fails safe; log mode fails open.
* [DR-0007](0007-cascade-and-pipelining-for-the-cm4.md) - Fit the CM4 with conservative cascades, then pipeline the filter one tick behind.
* [DR-0008](0008-rust-first-for-the-core.md) - Write the core once, in Rust, in the package crate; Python for offline tooling.
* [DR-0009](0009-compute-in-rust-p99-first.md) - Optimise the shipped Rust filter, p99 first, by comparison until Pollen's requirements are known.
* [DR-0010](0010-defer-daemon-integration.md) - Defer daemon deployment; keep the hook as a prototype and integrate in apps for now.
* [DR-0011](0011-pollen-fine-meshes-in-safeshell.md) - Ship SafeShell on Pollen's fine collision meshes; keep rim60 as the study's reference.
* [DR-0012](0012-speed-not-force.md) - SafeShell limits speed and lets slow contact through; a strong static press belongs to motor control.
* [DR-0013](0013-guard-defaults-to-50-hz.md) - SafeShell's guard assumes 50 Hz by default and warns when the loop runs elsewhere.
