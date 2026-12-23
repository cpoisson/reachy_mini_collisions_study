# Changelog

All notable changes to the study. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and the study follows [semantic versioning](https://semver.org/spec/v2.0.0.html) as described in the
README's "Versions" section. Every finding comes from one robot with one shell.

## [Unreleased]

### Changed

- Use Target clearance, Predictive clearance and Whole-move optimisation in the operator UI and study presentation (#58),
  and in the rest of the docs, with names for the two modes of Predictive clearance (#60).
- The limit-sweep test no longer depends on the speed of the machine running it (#65).
- The deck has a conclusion and a next-step slide, no placeholder, and states SafeShell's current state (#77).

- The repository is organised by study question (#51): each experiment in `experiments/NN_<question>/` with its
  scripts, results and a README (question, command, runtime, inputs, conclusion, decision record); the operator and
  safety tooling in `robot/` (`python -m robot.stop_now`, ...); the meshes derived from Pollen's design files in
  `assets/meshes/` with their licence notice; the Rust crate in `experiments/08_native_cost/`, the daemon patches
  in `experiments/09_daemon_hook/upstream/`. `docs/log.md` now holds the lab notebook. Moves done with `git mv`.
- The study's copy of the `reachy-mini-safeshell` package is removed; the package lives in its own repository.
- The scripts of experiments 10, 12 and 13 and the docs follow the package's current names (`adjust`,
  `PredictiveFilter`, `make_predictive_filter`, `SAFESHELL_PREDICTIVE_CONFIG`); experiment 11 stays on the version it
  names (#78).

### Added

- Experiment 12 and DR-0013: what a wrong `rate_hz` costs SafeShell's live filter, and a prototype on the time
  elapsed between calls that failed its gate; `guard` defaults to 50 Hz and warns when the loop runs elsewhere
  (cpoisson/reachy-mini-safeshell#33).
- Experiment 10 judges the package's live filter (`SafePoseFilter`) on the 45 parity moves with the Python reference
  (cpoisson/reachy-mini-safeshell#20).
- Experiment 11 and DR-0011: SafeShell uses Pollen's fine collision meshes instead of rim60 (#67).
- The upper-lip check of the shell mesh (`experiments/06_rods/lip_check.py`, #56): the point closest to the axis is
  on the top edge at every azimuth, the lip must be a profile and the wall needs 2 segments; the cuts at true scale
  for checking on the physical shell.
- A smooth rod-lip model behind an option (`RodLip(geometry="spline")`, `V2Config.rod_lip_geometry`, Python only;
  the table stays the default) and its evaluation against the table (`experiments/06_rods/lip_model_eval.py`, #56):
  never farther than the mesh, but with the rod rule unchanged it costs expressiveness at the back lip (mean velocity
  correlation 0.901 → 0.872, seven library moves losing more than 0.05) and leaves a predicted rod contact on
  go_away1; not kept.
- A locked environment, `requirements.lock` (Python 3.12, reachy_mini 1.15.1), replacing `requirements.txt`.
- `python -m experiments.reproduce`: reruns the offline experiments in a copy of the checkout and compares their
  outputs with the committed results; the fast set runs in CI. A link checker for the docs and the deck in CI.

## [1.0.0] - unreleased

First public release of the study. Community project, not affiliated with or endorsed by Pollen Robotics.

### The study

- **The problem, measured.** 13 moves labelled hit or no hit on a real robot (`data/played_2026-12-16/`), then
  operator before/after sessions (`data/labels_operator_2026-12-17.jsonl`). Contact is lateral, on the rim, and
  depends on tilt, x/y shift and yaw together; the Stewart rods also hit the lip of the opening.
- **The methods compared:** lookup tables, tilt cones, a plane filter, sphere proxies, Placo's self-collision
  check and GJK on convex pieces, for cost on the CM4 and range lost on the whole emotions and dances library.
  GJK between the head hull and convex shell pieces won ([DR-0001](docs/decisions/0001-gjk-on-convex-pieces.md)).
- **Geometry:** the refined rim decomposition of Pollen's visual shell (`rim60`) and the exact head hull, with the
  differences we measured between the coarse collision meshes and the visual meshes (`experiments/02_convex_geometry/`).
- **Filters:** the reference per-tick filter (B2a), filter v2 with lag prediction, look-ahead, regional margins,
  the rods' approach-speed rule and a gentle approach for retract poses, and offline whole-move optimisation
  ([decisions](docs/decisions/index.md)).
- **Real-time:** the native (Rust) filter v2 in full and causal modes, its cascades, and CM4 timings on a
  standalone bench beside an idle daemon, motors on (p99 6.1–6.8 ms per tick, maxima 10.6–13.6 ms; an opt-in
  pipelined mode). Offline only: the native filter has not run in the daemon on the robot.
- **Tools:** the animation checker, the live operator console with limit sweeps, safe robot tooling, and the
  safety protocol for physical tests.
- **The deck** in `presentation/`.

### The package

- The first version of `reachy-mini-safeshell` was developed here (details below). The package now lives in
  [cpoisson/reachy-mini-safeshell](https://github.com/cpoisson/reachy-mini-safeshell), which builds and releases
  it. This repository builds and publishes no package: its distribution is renamed
  `reachy-mini-collisions-study` (marked "Private :: Do Not Upload"), the native extension
  `reachy-mini-collisions-study-native`, and the wheel and publish workflow is replaced by the study's tests
  (`.github/workflows/tests.yml`).

### The integration proposal to Pollen

- A daemon hook between the daemon's offsets and IK, with off, log and enforce modes
  (`experiments/09_daemon_hook/upstream/daemon_pose_filter_hook*.patch`, [docs/daemon_integration.md](docs/daemon_integration.md)),
  tested in the daemon's mockup simulation.
- A draft report on the differences we measured between the coarse collision meshes (commented out in Pollen's
  URDF) and the visual meshes ([docs/upstream/collision_model_report.md](docs/upstream/collision_model_report.md)),
  being shared with Pollen.

## reachy-mini-safeshell 0.1.0, as developed here (released from cpoisson/reachy-mini-safeshell)

First packaged version of the study's library as `reachy-mini-safeshell` (import `reachy_mini_safeshell`; the
implementation package stays `reachy_collision`). Community project, not affiliated with or endorsed by Pollen Robotics.

- Public API: `protect` (filter v2 on whole moves, cached in the user cache directory), `check` (the move checker),
  `SafePoseFilter` (per-tick filter v1, native when available), `play` and `to_dataset`.
- No mesh ships. `python -m reachy_mini_safeshell.build_geometry` builds the rim60 shell model from the installed
  `reachy_mini` meshes (CoACD, `geometry` extra) and verifies it against the study's reference; without it the
  package falls back to Pollen's coarse blocks with a warning.
- Pure-NumPy GJK/EPA backend where coal has no wheel (Windows, Python 3.14).
- Optional native wheel `reachy-mini-safeshell-native` (Rust, abi3, Linux x86_64/aarch64, macOS arm64/x86_64,
  Windows x86_64), built in the package's repository.
- Checker CLI: `reachy-collision-check` / `safeshell-check`.
- Filter v2 (#30): own approach-speed rule for rod 5 (robot's right side), front-left head bias 4.9 → 6.5 mm,
  and a smoothed head shaping envelope (`shape_smooth_ticks`, Python only for now).
- Filter v2 (#42, Python only until #44): a coupled tracking model, one rigid head on six servos
  (`data/tracking_model.json`, both channels), and a head margin that grows with the approach speed, per region
  (`head_static_mm`, `head_tau_s`, `head_cap_mm`, `head_vfloor_mm_s`, `head_margin_mm`). It replaces the static
  regional bias, which the native port keeps for now.

[Unreleased]: https://github.com/cpoisson/reachy_mini_collisions_study/compare/v1.0.0...HEAD
[1.0.0]: https://github.com/cpoisson/reachy_mini_collisions_study/releases/tag/v1.0.0
