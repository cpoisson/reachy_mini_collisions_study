# Experiments

One folder per study question. Each holds the scripts, the committed results (`results/`) and a README: the
question, the commands, the runtime, the inputs and whether they are in git, whether it needs the robot, the outputs,
the conclusion and the decision record. The rejected experiments are kept: they explain the method.

| | question | needs | decision |
|---|---|---|---|
| [01 envelopes](01_envelopes/README.md) | Is there a cheap check (table, proxy, cone, plane, Placo, GJK) that keeps the head off the shell? | recorded data | [DR-0001](../docs/decisions/0001-gjk-on-convex-pieces.md) |
| [02 convex geometry](02_convex_geometry/README.md) | How close are Pollen's collision meshes to the real shell, and do finer convex pieces do better? | recorded data | [DR-0001](../docs/decisions/0001-gjk-on-convex-pieces.md), [report](../docs/upstream/collision_model_report.md) |
| [03 lag tracking](03_lag_tracking/README.md) | Where will the head really be, given the targets sent? | robot logs (not published) | [DR-0003](../docs/decisions/0003-predict-the-lag.md) |
| [04 Target clearance](04_filter_v1/README.md) | Does a per-tick filter keep the margin, and what does it cost in motion? | recorded data | [filter B2a](../docs/filter_b2a.md) |
| [05 Predictive clearance](05_filter_v2/README.md) | Does checking the predicted pose remove the contacts Target clearance left? | recorded data; robot logs for the calibration | [DR-0002](../docs/decisions/0002-per-tick-filter-and-whole-move-optimisation.md), [DR-0003](../docs/decisions/0003-predict-the-lag.md) |
| [06 rods](06_rods/README.md) | Do the Stewart rods hit the shell, and how do we guard them? | robot logs and shock recordings (not published) | [DR-0004](../docs/decisions/0004-rods-as-a-second-step.md) |
| [07 trajectory optimisation](07_trajectory_optimisation/README.md) | Does correcting a known move as a whole keep more of it? | recorded data | [DR-0002](../docs/decisions/0002-per-tick-filter-and-whole-move-optimisation.md) |
| [08 native cost](08_native_cost/README.md) | Can Predictive clearance run within the tick, in Rust, on the CM4? | recorded data; the robot for the CM4 timings | [DR-0007](../docs/decisions/0007-cascade-and-pipelining-for-the-cm4.md) |
| [09 daemon hook](09_daemon_hook/README.md) | Can the daemon filter every pose command? | Pollen's daemon in simulation | [DR-0005](../docs/decisions/0005-integration-positions.md), [DR-0006](../docs/decisions/0006-enforce-fail-safe-log-fail-open.md) |
| [10 parity with the package](10_parity_safeshell/README.md) | Does reachy-mini-safeshell's Rust filter match the study's Python filter? | the package installed | – |
| [11 stock meshes](11_stock_meshes/README.md) | Can SafeShell use Pollen's collision meshes instead of rim60? | SafeShell `4bbbf0b` and rim60 built | – |
| [12 guard rate](12_guard_rate/README.md) | What rate should SafeShell's `guard` assume when the app's loop rate is unknown? | SafeShell `afbe52a`, and `a7ddffe` for the elapsed-time prototype | [DR-0013](../docs/decisions/0013-guard-defaults-to-50-hz.md) |
| [13 slow contact](13_slow_contact/README.md) | Can approach speed replace SafeShell's list of resting moves? | the package installed; robot logs (not published) | [DR-0012](../docs/decisions/0012-speed-not-force.md) |

`shared/` holds the ground-truth and motion helpers (`common.py`, `motions.py`) that 01, 02, 08 and `robot/` import.
The library the experiments converged on is `reachy_collision/` at the root; the meshes derived from Pollen's design
files are in [assets/meshes/](../assets/meshes/README.md).

Every finding comes from one robot with one shell.

## Environment

Python 3.12, from the repository root:

```sh
uv venv -p 3.12 .venv && . .venv/bin/activate
uv pip install -r requirements.lock        # pinned: reachy_mini 1.15.1, placo 0.9.14, coal 3.0.1, ...
uv pip install -e . --no-deps
(cd experiments/08_native_cost && maturin develop --release)   # the native extension (needs a Rust toolchain)
```

The emotions dataset is downloaded from Hugging Face at a pinned revision on first use; afterwards
`HF_HUB_OFFLINE=1` reads it from the local cache.

## Reproduce and compare

```sh
python -m experiments.reproduce              # the fast set (the `tests` workflow runs it)
python -m experiments.reproduce --all        # every step whose inputs are present
python -m experiments.reproduce 04 06        # the steps of some experiments
python -m experiments.reproduce --list       # the steps, their inputs and how each output is compared
```

The runner copies the tracked files of the checkout into a temporary directory, links in the inputs that are not in
git when they are present, runs each step there and compares its outputs with the committed files. JSON and text are
compared exactly where the script is deterministic; the fields and lines that hold timings or commit hashes are left
out, and the few outputs of iterative optimisers are compared with a stated tolerance (`rtol`/`atol` in the list).
Figures and timing-only files are not compared. The results were made on a Mac: on Linux (CI) a few floats differ in the last digits, hence the small tolerances, and `export_s0` and `filter_parity` take a different decision on a handful of ticks near the shell, so CI runs them without comparing their outputs. Nothing in the checkout is overwritten.

Not in the runner: the tables of 01 (`build_all.sh`, about 10 min, not in git), the CoACD decompositions of 02, the
daemon simulation of 09 (timings of a live process), the parity run of 10 and the grids of 12 (they need the package; 12's
reports are in the runner), plus everything
measured on the robot.

## Reproduction status

Measured on a Mac M2 Pro on 2026-12-18 with `--all` (about 1 h).

- **Fast set** (`python -m experiments.reproduce`, about 2.5 min, also in the `tests` workflow, by hand): 01 check_model, sensitivity, fit_plane,
  tilt_cone; 02 seams, rim60 probes; 04 export_s0; 08 filter_parity: all reproduce.
- **01 and 02**: every compared result reproduces, once timings are left out. `real_eval_m3.txt` was made with
  `--mesh-delta 0.34` (the default is 0.59), and `evaluate_mesh_m5` needs `--table` with the 8-20-2.5 table: the
  README's former command for it stopped with a KeyError.
- **Do not reproduce** (kept as committed, follow-up in [#55](https://github.com/cpoisson/reachy_mini_collisions_study/issues/55)):
  - 03 (all), the 05 calibrations (`v2_calibration.json`, `head_rule.*`) and 06 except `shocks.json`: the scripts
    read every run in `logs/ui`, which has grown since (217 runs at 1× against 198 for the coupled model), and the
    run list was not recorded.
  - 04 `filter_b2a_m5.*` and `filter_b2a_m8.*` (pollen-coarse): committed before the `head_radius_m` fix (cebe4a8),
    now stale (dance3 at 5 mm: 43 modified ticks committed, 19 now). `filter_b2a_rim60_m3.*` reproduces.
  - 05 `filter_v2_eval*`: differs by hundredths of a millimetre on the predicted clearances.
- **07:** the optimised dying1 reproduces (same minimum clearances, same acceptance); the per-tick filter baseline
  in the same JSON differs (z amplitude ratio 0.599 against 0.585, pollen-coarse, see 04), and the script then exits
  with an error in the runner's copy before writing `demo/s0/dying1.optimized.json` (cause not yet found, #55).
- **08:** `filter_parity_mac.txt` reproduces. `v2_cascade_check.txt` keeps 0 violations, but its tightness
  statistics for the regional slack differ (p50 0.938 against 1.038 mm); `v2_native_eval.json` differs slightly
  (dying1 causal velocity correlation 0.9216 against 0.9220).

## Inputs not published

These inputs were recorded on the robot and stay out of git. The results computed from them are committed, but
cannot be recomputed from a clone of this repository.

| input | size | what | results that need it |
|---|---:|---|---|
| `logs/ui/*.jsonl` | 323 MB, 258 runs | telemetry of the live UI (measured and target poses and joints at 50 Hz), 2026-12-17 and 2026-12-18 | 03 (all), 05 `v2_calibration.json` and `head_rule.*`, 06 `stewart_rods.*` (live part), `rod_lip_eval.*`, `rod_recalibration.*`, `overshoot_model_rods.json`, `rod_retest.json`; the deck's rod section (`presentation/tools/rods_section.py`) |
| `data/shocks/`, `data/shocks_noimu/` | 16 MB, 14 MB | IMU and microphone around the contacts of 2026-12-17 | 06 `shocks.json` (and through it the shock section of `stewart_rods.txt`) |
| `data/labels_live.jsonl` | 4 kB | contact labels typed in the live UI | none of the committed results |
| `data/videos/` | 58 MB | videos of the sessions; they may show the operator's hand | none |

`data/played_2026-12-16/` (the 13 labelled runs) and `data/labels_operator_2026-12-17.jsonl` (the operator's labels)
are in git.
