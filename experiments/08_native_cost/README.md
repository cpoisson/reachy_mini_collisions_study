# 08 Native cost: can filter v2 run within the tick, in Rust, on the CM4?

**Question.** Ported to Rust, do the clearance, filter v1 and filter v2 give the Python results, and do they fit the
control loop's budget on the Mac and on the robot's CM4 (5 ms per tick for the filter)?

**Conclusion.** The port matches Python (filter v2 full mode: 34/39 moves within 0.1 mm / 0.1°, verdicts identical on
all; the rest are as sensitive in Python). Causal filter v2 costs 0.92 ms p99 on the Mac. On the CM4, on a standalone
bench beside an idle daemon (motors on), p99 went from 13.9 to 6.9 ms with the head cascade, then 6.1–6.8 ms with the
rod cascade: the 5 ms target is missed, hence the pipelined hook. The cascade is conservative: 0 violations on 127,377
head poses and 698,874 rod values. Records: [filter v2](../../docs/filter_v2.md) ("Native port"),
[DR-0007](../../docs/decisions/0007-cascade-and-pipelining-for-the-cm4.md), the raw CM4 bench of the released
package in `results/cm4_bench_0.1.0a1.txt` ([SafeShell daemon adapter](../../docs/safeshell-daemon-adapter.md)).

| | |
|---|---|
| Needs | recorded data only for the Mac results; the robot (a CM4 bench over ssh, no motion) for the `v2_native_cm4_*` and `cm4_bench_*` files |
| Inputs in git | the crate (`src/`, `Cargo.lock`), `data/played_2026-12-16/`, the emotions dataset, `reachy_collision/filter_v2_config.json`, the lag models of [03](../03_lag_tracking/README.md) and [06](../06_rods/README.md), the limit sweeps of `demo/sweeps.py` |
| Inputs not in git | none (a Rust toolchain to build the extension) |
| Runtime (Mac M2 Pro) | build 1–2 min; filter_parity 2 min (measured); the other checks and benches a few minutes each (estimated) |
| Outputs | `results/`: `filter_parity_mac.txt`, `v2_parity_mac.txt`, `v2_cascade_check.txt` (deterministic checks); `bench_mac.json`, `bench_filter_mac.json`, `v2_native_eval*.{txt,json}` (timings on the Mac); `v2_native_cm4_*`, `cm4_bench_0.1.0a1.txt` (timings on the CM4, run on the robot with `safeshell-bench` and `v2_eval.py`) |

## Reproduce

From the repository root, after building the extension (`(cd experiments/08_native_cost && maturin develop --release)`):

```sh
export HF_HUB_OFFLINE=1
python -m pytest experiments/08_native_cost/tests -q            # clearance, filter and filter v2 tests (not in CI, #44)
python experiments/08_native_cost/tests/parity.py 4000          # verbose clearance parity report
python experiments/08_native_cost/filter_parity.py              # -> results/filter_parity_mac.txt
python experiments/08_native_cost/v2_parity.py                  # -> results/v2_parity_mac.txt
python experiments/08_native_cost/cascade_check.py              # -> results/v2_cascade_check.txt
python experiments/08_native_cost/bench.py                      # clearance timings -> results/bench_mac.json
python experiments/08_native_cost/bench_filter.py --max-queries none,256   # -> results/bench_filter_mac.json
python experiments/08_native_cost/v2_eval.py                    # causal vs full + cost -> results/v2_native_eval.{txt,json}
python experiments/08_native_cost/v2_eval.py --library --out experiments/08_native_cost/results/v2_native_eval_library
python experiments/08_native_cost/v2_eval.py --set max_queries=150 --out experiments/08_native_cost/results/v2_native_eval_cap150
python -m reachy_collision.bench --json bench.json              # the CM4 bench (safeshell-bench), run on the robot
```

The `cap150` command is inferred from its report's header ("Causal overrides: {'max_queries': 150}"). Timings vary
from run to run; the runner compares the deterministic files and the non-timing fields:
`python -m experiments.reproduce 08`.

## The crate

A small Rust library, exposed to Python with PyO3. `FilterV2` is filter v2 (full mode with look-ahead, and a causal mode for the daemon hook). `Filter` (A3b) is the whole reference filter of `reachy_collision/filter.py` in one call per tick; `Clearance` (A3) returns the signed distance between the Reachy Mini head and its shell. It is the same quantity `experiments/shared/common.py` computes today with coal and the coarse convex meshes, but about 3-4x faster per call and callable in batch. Findings apply to one robot with one shell.

## Filter v2 (`FilterV2`, `src/v2.rs`)

The native port of `reachy_collision/filter_v2.py` (docs/filter_v2.md "Native port"). One Rust core, two modes:

```python
from glue import build_v2                       # rim60 + exact head hull, rim-lip rods, both lag models
f = build_v2(V2Config(rate_hz=50))             # parameters from reachy_collision/filter_v2_config.json
r = f.run(heads, body_yaws, tag)               # full mode: the whole move, look-ahead; dict of per-tick arrays
c = build_v2(causal=True, mode="enforce")      # causal mode, for the daemon hook (V2_CAUSAL_DEFAULTS)
pose, body_yaw, cls, slack_mm, flags = c.step(pose, body_yaw, now, tag=None)   # one call per tick
c.last; c.reset(); c.set_budget(deadline_s, max_queries); c.predict_move(body_poses)
```

* **Full mode** is the Python filter step by step, with the same arithmetic: effective request, look-ahead shaping (target, then 3 rounds on the predicted measured poses of the shaped sequence), the per-tick gate, projection onto the gate by finite differences, bisection, hold, G6. IK and FK are Pollen's crate, called as the Python does.
* **Causal mode** runs on live targets only. The lag model runs on the history of the outputs already sent. The request is extrapolated over the horizon (`extrapolate`: `velocity`, the default; `accel`, constant acceleration that never reverses and is capped at `speed_factor` × the last steps; `hold`). Shaping keeps its corrections per tick: a correction found for a future tick is added to that tick's entry, so detecting it again on the next ticks plays the role of the full mode's rounds. The gate is the full mode's. The slide projects onto the binding constraint only, which is the target, the worst predicted head pose or the worst predicted rod pose. The speed rule uses the request's peak step over the last `speed_window_s` (0.5 s), with the release floor.
* **Shared parameters.** `reachy_collision/filter_v2_config.json` is read by the Python filter and by `glue.build_v2`. It holds the head bias per region, the rod rule per rod (`rod_static_mm`, `rod_vcap_mm_s`, `rod_tau_s`, `rod_cap_mm`, `rod_margin_mm`, one value per rod 1..6), both lag models (as a path or inline), the release floor, the speed factor and the horizons. Tuning needs no rebuild. `SAFESHELL_V2_CONFIG` points to another file: it sets the defaults of `V2Config()`, and so of `FilterV2()`, `filter_move()` and `build_v2()`, in Python and native alike. It is read once, at import. An explicit `V2Config(...)` or `V2Config.from_file(path)` takes precedence.
* **Fail-safe in enforce mode.** A failure that leaves no accepted output to hold never passes the request on: a failed or unreachable seed, or a deadline overrun or error right after a reset. An unreachable seed is not an error and does not latch: the next reachable request seeds. The tick returns a NaN pose with the flag `no_safe_output`, and the daemon adapter raises so that the daemon keeps its previous joints. With an accepted output, a failure holds it. A budget hold keeps the pose and the yaw of that output together. A predicted pose that FK cannot solve rejects the candidate (head, rods and steady state), in Python too.
* **The cascade, causal only** (`cascade`, `cascade_band_mm` 10). Stage 1 is a lower bound per rim60 piece, without narrow phase (`Core::for_each_piece_bound` in `src/lib.rs`): bounding spheres, plus separating axes along the piece's last GJK normal and along the line between the centres. For the regional slack, each piece also subtracts the largest bias its witness can have (`BiasMap`). A pose whose bound is at least `cascade_band_mm` above the decision is settled there. Otherwise stage 2, the exact GJK/EPA, runs best-first: pieces are queried in the order of their bounds, and only while a bound is below the best value (`Core::best_contact`). `cascade_check.py` checks that stage 1 never exceeds the exact value (`experiments/08_native_cost/results/v2_cascade_check.txt`: 0 violations on 127,377 poses). With no budget, the outputs are bit-identical with and without the cascade.
* **Head poses past the horizon.** The head channel is also predicted every `tail_step_s` (0.06 s) up to `tail_s` (0.32 s), where the fitted step responses peak, as in the Python filter (parity kept). The rods keep their step.
* **Exact shortcuts, causal only.** These change the cost and leave the decisions as they are:
  * analytic IK without allocation, and FK by chord Newton on it, with the Jacobian cached;
  * a displacement bound chained along the predicted poses, so only poses that may be inside the margin are queried;
  * sphere bounds per group of rim rows in the rod test;
  * the analytic clearance gradient in place of finite differences;
  * a gate evaluation that stops at the first component below the floor;
  * a steady-state tick that returns the previous result;
  * one candidate evaluation per gate decision, the rods or the head poses first depending on which last rejected a candidate, and the rods computed once;
  * the rod test's row groups pruned against the best distance found at the base azimuth, with no sort and no allocation, and whole azimuths pruned by a capsule around their rows (same result);
  * rod stage 1 (`rod_cascade`): capsule bounds per rod, and the exact rod search only where a value can still change a decision, the speeds or a report, lowest bound first (bit-identical outputs; 61 % of rod values settled; `cascade_check.py` checks the bound);
  * the IK at the FK Jacobian's base point reused as the first Newton iterate;
  * the head hull's support search started from a cube-map table of maximising vertices.
* **Bounded work, fail-safe.** `max_queries` (GJK calls per tick, default 600) is split between shaping (`shape_share` 0.4) and the gate. Out of budget, shaping stops and the gate keeps the best candidate it has already accepted, or holds. A pose that has not passed the gate is never returned, and seeding is not budgeted. `deadline_s` (off by default) is checked before every query. On an overrun the state is restored and the last accepted output is held (flag `deadline`). Three failures in a row latch until `reset`. Log mode passes the request through.

### Parity, full mode against Python (`v2_parity.py`, `results/v2_parity_mac.txt`)

The 25 moves of the live UI's simple page and 15 library moves (39 distinct):

* **35/39 identical** (rerun with the tail checks; 34/39 before): same class on every tick, output within 0.1 mm / 0.1°. Predicted-contact verdicts are identical on 39/39.
* **The other five** are explained by the Python filter's own sensitivity. With the request moved by 1 nm, the Python filter itself moves as much: dance3 20.8 mm (native vs Python 26.5 mm), calming1 5.7 mm (4.9), dance2 0.13 mm (0.28) and irritated2 0.13° (0.16°).
* **Where the sensitivity comes from:** dance3 and calming1 have ill-conditioned rod projections (up to 20 mm per tick, with rods at 280–320 mm/s). Every individual correction matches to 1.3e-6 when given the same input.
* **jackson_square:** one tick lands on the gate boundary (slack +0.300 against +0.002 mm), 0.33 mm.

The native run is 4.3× faster on the whole move (38 s against 164 s for the 39 moves).

### Causal against full, and cost (`v2_eval.py`, `experiments/08_native_cost/results/v2_native_eval*.txt`)

See docs/filter_v2.md "Native port" for the table and the explanation. With the cascade, causal costs 208 / 915 / 1,273 µs per tick on the Mac (p50 / p99 / max; before 538 / 2,577 / 3,204), with 9 GJK calls per tick at the median (before 62).

### Timing bench for the robot (`reachy_collision/bench.py`)

`HF_HUB_OFFLINE=1 python -m reachy_collision.bench`, also installed as `safeshell-bench`, is a standalone CLI (the moves come from a prepopulated Hugging Face cache; without `HF_HUB_OFFLINE=1` the loader may try the network). It feeds library moves to the causal filter, one `step` per tick, in one process. It reports the cost per tick class (p50 / p99 / max), the GJK calls per tick, the stage-1 settle rate and the fail-safe flags. It sends nothing anywhere: no motion, no daemon call, and the moves come from the local Hugging Face cache. It runs over ssh on the CM4 with the package and the native wheel installed and the rim60 geometry built (`python -m reachy_collision.build_geometry`). Use `--library` for every move, `--set key=value` for config overrides and `--json` to keep the per-move figures. Stop the daemon backend first: contention distorts per-tick latencies.

### Tests

`tests/test_v2_native.py` (19 tests, about 15 s):

* full-mode parity on 5 moves;
* prediction and the per-rod rule against Python, with different parameters per rod;
* in causal mode: the slack invariant and the rod rule on 4 moves, and the speed bound;
* deadline (hold, latch, reset), log mode, a tiny budget (never an unchecked pose, no latch);
* the shared parameter file;
* the cascade: stage 1 conservative on sampled and perturbed poses, and the same outputs with and without it.

`tests/test_daemon_hook.py` covers the `v2-causal` factory.

## The filter (A3b)

```python
from glue import build_filter                                  # geometry profile + kinematics + FilterConfig
f = build_filter("rim60", FilterConfig(margin_mm=3.0))         # or "pollen-coarse"; extra kwargs override the config
f.reset(measured_pose, measured_body_yaw)                      # seed from the measured state
pose, body_yaw, tick_class, slack_mm, flags = f.step(request_pose, request_body_yaw, now, tag=None)
f.last                                                         # dict: request clearance/slack, resolved body yaw, joints, cost, queries...
```

* **Same semantics as the Python filter**, candidate by candidate: effective request (joint saturation, unreachable requests), slack, projection with pinched pieces, release, bisection, slide, escape, hold-last-safe, the release floor scaled by the slack, output speed ≤ max(request step, floor), the segment check with bounded subdivision, the single gate, enforce/log modes, failure count and latch (`unlatch`). The state (last accepted output, deviation being released, latch) lives in Rust.
* **Classes**: `ordinary`, `releasing`, `projecting`, `penetrating`, `fallback`. **Flags**: `modified`, `rate_limited`, `limit_clamped`, `unreachable`, `allowed`, `budget`, `deadline`, `error`, `latched`, `log`.
* **IK, joint limits and FK run in Rust**: the crate depends on Pollen's `reachy_mini_rust_kinematics` (git tag v1.0.3, Apache-2.0, the same source as the PyPI 1.0.3 wheel the daemon uses) and calls `inverse_kinematics_safe` and `forward_kinematics` exactly as `reachy_collision/kinematics.py` does. There is no Python split and no callback per candidate. Its crate also builds a cdylib, hence `.cargo/config.toml` (macOS link flag).
* **Allowlist**: `allow_tags=[...]` (native, the `move_allowlist` equivalent) or `f.allowlist = hook(pose, body_yaw, tag, clearance_mm, slack_mm) -> bool` (Python, called once per tick, keeps the GIL for that tick).
* **Not ported**: `margin_map` (the native margin is a constant; `build_filter` refuses a map). `now` only sets the tick interval when `rate_hz <= 0`; by default the rate is fixed, as in Python.
* **Per-tick budget** (not in Python): `max_queries` (default 256) caps the GJK/EPA calls of the candidate search. It is checked before each clearance query, so a tick makes at most `max_queries + 2 × pieces` calls and at most 16 gate evaluations (IK + 3 FK iterations each). When it runs out, the best candidate already accepted by a bisection is kept, otherwise the last accepted output is held (`fallback`, flag `budget`). Holding is always safe, so the budget costs fidelity, not safety. `max_queries=None` gives the Python semantics.
* **Deadline**: `deadline_s` (default off) is checked before every clearance query and kinematics call, and again at the end. On overrun the tick is a failure: the state is restored and the last accepted output is returned (flag `deadline`); three in a row latch. A pose that has not passed the gate is never returned. Log mode fails open.
* **Hull support**: hulls use a hill-climbing support function on their vertex graph (exact on a convex polytope, warm-started per shell piece), and pieces are pruned with a support-function bound along the centre line before GJK. This took the 2,233-vertex exact head hull from about 100 to 54 µs per rim60 query on the Mac. A simplified hull (`simplify_head.py`) was not adopted: a subset with an inward error of 0.53 mm (587 vertices) is only 1.4× faster. `build_filter(head_vertices=..., extra_margin_mm=...)` takes one if needed later.

### Parity with the Python filter (`filter_parity.py`, `results/filter_parity_mac.txt`)

All 107 library moves at 50 Hz, pollen-coarse at 5 and 8 mm and rim60 at 3 mm, without budget:

* Against the Python filter on the same (native) distances: 107/107 moves, same class on every tick, output within 0.001 mm / 0.001°. The port itself is exact.
* Against the Python filter as is (coal distances): 102–103/107 moves within 0.1 mm / 0.1° with identical classes, including all eight S0 moves (`tests/test_filter_native.py`). The others are the moves that start inside the margin (`mini-deep-sleep`, `toc-toc-toc`, `waiting`; up to 5.9 mm / 11°) and a few that sit on the boundary (`wake-mini-up`, `write-tag`, `irritated2`; up to 0.43 mm / 0.31°). coal and parry differ by 0.01–0.03 mm on some near-contact poses (an exact QP check put both above the true distance on one such pose: coal +0.025 mm, parry +0.015 mm). Inside the margin the slack may not decrease, so such a difference flips hold/move decisions and the two outputs then follow different paths, both valid.

### Cost on the Mac (M2 Pro, `bench_filter.py`, `results/bench_filter_mac.json`)

Whole step in Rust, IK/FK included, 13 recorded runs and 107 library moves (38,476 ticks); µs p50 / p99 / max. The Python call adds about 1 µs.

| class | pollen-coarse 5 mm, no budget | same, `max_queries=256` | rim60 3 mm, no budget | same, `max_queries=256` |
|---|---|---|---|---|
| ordinary | 11 / 48 / 355 | 11 / 48 / 282 | 27 / 158 / 5,198 | 27 / 74 / 869 |
| releasing | 13 / 156 / 2,334 | 13 / 165 / 455 | 51 / 1,042 / 8,893 | 55 / 916 / 1,091 |
| projecting | 28 / 137 / 965 | 28 / 119 / 354 | 212 / 1,754 / 26,153 | 198 / 763 / 1,016 |
| penetrating | 139 / 642 / 1,948 | 97 / 379 / 437 | 867 / 6,851 / 17,944 | 496 / 1,261 / 1,653 |
| fallback | 252 / 293 / 311 | 253 / 447 / 545 | 2,205 / 2,828 / 2,926 | 1,284 / 1,522 / 1,671 |
| ticks hitting the budget | – | 429 (1.1 %) | – | 2,001 (5.2 %) |

The Python reference takes 136 µs (coarse) and 282 µs (rim60) per ordinary tick at the median, and up to 23 ms and 152 ms per tick. Without a budget the native worst tick is 26 ms (rim60): the cost comes from the number of queries (candidate cascade × segment subdivision, up to 7,284 GJK calls), not from each query. With the budget the worst tick is bounded and was 0.55 ms (coarse) and 1.7 ms (rim60) on the Mac. The CM4 has not been measured (A6). If it is about 10× slower, as estimated in A1b, the 1 ms worst-class target needs a budget of about 32–64 calls with pollen-coarse. With rim60, even the median penetrating tick would miss it.

### Tests

`python -m pytest tests -q` also runs `tests/test_filter_native.py` (53 tests, about 12 s): parity on the S0 moves (both geometries) and a 14-move library sample, exactness on the start-inside moves, the slack invariant and sampled segments with and without budget, non-decreasing slack from inside, the speed bound, deadline (hold, latch, unlatch, mid-tick overrun), log mode, allowlist, budget.

## The clearance (A3)

```python
import reachy_collision_native as rcn
nat = rcn.Clearance(head_vertices, shell_pieces, t_bd0_inv, head_z_offset=0.177)   # once
signed_mm, witness_head, witness_shell, normal, piece = nat.clearance(pose, body_yaw)
d, wh, ws, n, piece = nat.clearance_batch(poses, body_yaw)                          # (N,6) or (N,4,4)
```

* `pose` is an SDK head pose, a 4x4 matrix or `[x, y, z, roll, pitch, yaw]` (metres, radians, extrinsic xyz). `body_yaw` converts it to the rotating-body frame, as `to_body_frame` does.
* The result is in millimetres, in the `body_down` frame. Positive means separated. Negative is the penetration depth, from parry's contact query (GJK, then EPA when the shapes overlap). parry's plain `distance` returns 0 on overlap, so it is not used.
* `normal` is a unit vector: moving the head along it increases the clearance. `piece` is the shell piece that sets the minimum.
* Every piece gets a bounding-sphere lower bound. Pieces are visited nearest first and the loop stops as soon as the next lower bound cannot beat the best distance found. This is exact. The optional `accept_above_mm` argument goes further: if every piece is farther than that value, the call returns the sphere lower bound without running GJK (`piece = -1`). The spheres are loose for the wide shell pieces, so this rarely fires near the robot's usable range; the exact pruning does most of the work.
* Vertices are passed from Python once (`glue.py` builds them from the same meshes and placements as `experiments/shared/common.py`'s `Clearance("mesh")`). The crate carries no geometry of its own, so a geometry profile change needs no rebuild.

## Build and test

```
uv venv -p 3.12 .venv && . .venv/bin/activate && uv pip install -r requirements.lock   # from the repository root
cd experiments/08_native_cost && maturin develop --release   # from this folder, so .cargo/config.toml applies
```

The commands are in "Reproduce" above.

The wheel is abi3 (`cp312-abi3`): one wheel per platform for every Python from 3.12.

## aarch64 Linux wheel (CM4)

Built on the Mac with zig as the linker, no docker needed for the build:

```
pip install maturin ziglang
rustup target add aarch64-unknown-linux-gnu
cd experiments/08_native_cost
maturin build --release --target aarch64-unknown-linux-gnu --zig --compatibility manylinux_2_28 -o dist
```

This gives `reachy_collision_native-0.1.0-cp312-abi3-manylinux_2_28_aarch64.whl` (about 410 kB with the filter). It was smoke-tested in a `python:3.12-slim` linux/arm64 container under docker: 200 filter ticks of `side_peekaboo` give the same outputs as on the Mac (max difference 1e-16). Nothing has been installed on a robot; timing on the CM4 is still to be measured (ticket A2/A6).

## Extend `reachy_mini_rust_kinematics`, or ship a separate wheel?

This is based on the installed wheel (v1.0.3) only, not its source repository: a judgement from how it is packaged, not a review of its code.

**Extending Pollen's crate**
* For: the robot already installs it, so no new dependency, no second wheel to version or ship in the daemon image, and the clearance could be called right next to the IK in one native call (the daemon needs IK, then FK, then distance per tick).
* Against: it becomes Pollen's code to maintain and review. A distance library (parry3d plus its dependency tree: nalgebra/glam, spade, rstar, and so on) is a much bigger dependency than a kinematics crate, and adds build time and wheel size for every user whether or not they use protection. Our geometry and filter will change while the study is still moving; waiting on their release cycle slows us down. If the check is meant to be optional (log mode by default, enforce opt-in), it should not live in the base wheel.

**Separate small wheel (what this directory is)**
* For: independent releases, no change to anyone else's code, easy to drop or replace, and Pollen can adopt it later by merging the single file `src/lib.rs`. It works today with the existing `ReachyMini` Python API.
* Against: one more wheel to build for aarch64 and to pin against the daemon version, and a second native call per tick (about a microsecond of Python/FFI overhead, negligible next to the ~10 µs query).

**Recommendation:** keep the separate wheel for now (through A3b and the pilot). Open the discussion with Pollen once the filter is validated (ticket E3); if they want it in the daemon image, offer it as an optional crate or cargo feature of their kinematics crate, so the base wheel stays small.

## Files

| File | Purpose |
|---|---|
| `src/lib.rs` | clearance core (hulls, broad phase, GJK/EPA) and the `Clearance` PyO3 class |
| `src/filter.rs`, `src/geom.rs` | the filter in plain Rust, pose helpers |
| `src/py_filter.rs` | the `Filter` PyO3 class |
| `src/v2.rs`, `src/py_v2.rs` | filter v2 (full and causal modes) and the `FilterV2` PyO3 class |
| `tests/test_v2_native.py` | filter v2 tests |
| `v2_parity.py`, `results/v2_parity_mac.txt` | filter v2 full mode against Python |
| `v2_eval.py` | filter v2 causal against full, cost per tick class |
| `glue.py` | builds the native objects from the Python geometry profiles and kinematics data; `run_native`, `NativeEnvelope`, `build_v2` (re-exported from `reachy_collision/_native.py`, which the package uses) |
| `tests/test_native.py`, `tests/parity.py` | clearance: pytest and a verbose report |
| `tests/test_filter_native.py` | filter tests |
| `filter_parity.py`, `results/filter_parity_mac.txt` | filter parity over the library |
| `bench.py`, `results/bench_mac.json` | clearance timings (A3) |
| `bench_filter.py`, `results/bench_filter_mac.json` | filter timings per tick class |
| `simplify_head.py` | simplified head hull and its inward error (not adopted) |
