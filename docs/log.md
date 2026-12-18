# Log

## 2026-12-18

* Brought over SafeShell's daemon adapter guide, app test protocol and raw CM4 benchmark; linked the existing Python/Rust parity report (#51).

* Pre-publication review fixes (#49): `plan.md` (filter v2 played on the robot, ticket V3 "validation before claims", E5 and D1b/D1d wording), `daemon_integration.md` and DR-0007 (CM4 figures from a standalone bench beside an idle daemon), `filter_v2.md` and `operator_session_2026-12-17.md` (neutral wording on the coarse meshes, no agent voice), `dev_notes.md` (CM4 wording).
* docs/ becomes an OKF v0.2 bundle (#35): `index.md`, this log, and decision records DR-0001 to DR-0007 in `decisions/`, drawn from the lab notebook and the plan. The README is rewritten for public readers; `AGENTS.md`, `CHANGELOG.md` (study 1.0.0) and `CITATION.cff` are added.
* `vision.md`: the study's vision.
* `stewart_rods.md`, `dev_notes.md`: sway retest after the rod 5 rule, per-side margins (#30).
* `filter_v2.md`, `dev_notes.md`: CM4 timings after the rod cascade with the daemon running, pipelined hook (#29, #37).
* `dev_notes.md`, `plan.md`, `daemon_integration.md`: integration of native v2, the daemon hook and the package merged (#34, #36).
* `live_ui.md`: limit sweeps. `plan.md`: tickets A3c, B4, C4, E1b, M1, I1. Operator retests of the rod approach-speed rule.

## 2026-12-17

* `stewart_rods.md`: rods recalibrated on the measured retest poses, then the approach-speed cap near the lip.
* `filter_v2.md`: filter v2 (rim60, rods, lag prediction, regional margins, gentle retract approach); operator retest results.
* `operator_session_2026-12-17.md`: manual inspections and contact labels.
* `trajectory_optimisation.md`: tracking model and optimised dying1 and headbanger_combo.
* `live_ui.md`: the live operator console and its simple page.
* `plan.md`: v3 then v4, status section, S0, G6, package tickets D1a–D1d; attribution to Pollen.
* `filter_b2a.md`, `geometry_diff.md`, `animation_checker.md`, `upstream/`: core library, reference filter, checker and the draft report to Pollen.
* `review_integration_options.md`, `future_work.md`: plane-filter review and two-rate architecture.
* `dev_notes.md`: the lab notebook starts.
