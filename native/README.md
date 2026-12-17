# native/: head/shell clearance and the safety filter in Rust (tickets A3, A3b)

A small Rust library, exposed to Python with PyO3. `Filter` (A3b) is the whole reference filter of `reachy_collision/filter.py` in one call per tick; `Clearance` (A3) returns the signed distance between the Reachy Mini head and its shell. It is the same quantity `common.py` computes today with coal and the coarse convex meshes, but about 3-4x faster per call and callable in batch. Findings apply to one robot with one shell.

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

### Parity with the Python filter (`filter_parity.py`, `filter_parity_mac.txt`)

All 107 library moves at 50 Hz, pollen-coarse at 5 and 8 mm and rim60 at 3 mm, without budget:

* Against the Python filter on the same (native) distances: 107/107 moves, same class on every tick, output within 0.001 mm / 0.001°. The port itself is exact.
* Against the Python filter as is (coal distances): 102–103/107 moves within 0.1 mm / 0.1° with identical classes, including all eight S0 moves (`tests/test_filter_native.py`). The others are the moves that start inside the margin (`mini-deep-sleep`, `toc-toc-toc`, `waiting`; up to 5.9 mm / 11°) and a few that sit on the boundary (`wake-mini-up`, `write-tag`, `irritated2`; up to 0.43 mm / 0.31°). coal and parry differ by 0.01–0.03 mm on some near-contact poses (an exact QP check put both above the true distance on one such pose: coal +0.025 mm, parry +0.015 mm). Inside the margin the slack may not decrease, so such a difference flips hold/move decisions and the two outputs then follow different paths, both valid.

### Cost on the Mac (M2 Pro, `bench_filter.py`, `bench_filter_mac.json`)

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
* Vertices are passed from Python once (`glue.py` builds them from the same meshes and placements as `common.Clearance("mesh")`). The crate carries no geometry of its own, so a geometry profile change needs no rebuild.

## Build and test

```
python -m venv .venv && . .venv/bin/activate
pip install -r ../requirements.txt coal-library maturin pytest
cd native && maturin develop --release   # run from native/ so .cargo/config.toml applies
export HF_HUB_OFFLINE=1                  # the emotions dataset from the local HF cache
python -m pytest tests -q                # clearance and filter tests
python tests/parity.py 4000              # verbose clearance parity report
python bench.py                          # clearance timings, writes bench_mac.json
python filter_parity.py                  # filter parity over the library, writes filter_parity_mac.txt
python bench_filter.py --max-queries none,256   # filter timings, writes bench_filter_mac.json
```

The wheel is abi3 (`cp312-abi3`): one wheel per platform for every Python from 3.12.

## aarch64 Linux wheel (CM4)

Built on the Mac with zig as the linker, no docker needed for the build:

```
pip install maturin ziglang
rustup target add aarch64-unknown-linux-gnu
cd native
maturin build --release --target aarch64-unknown-linux-gnu --zig --compatibility manylinux_2_28 -o dist
```

This gives `reachy_collision_native-0.1.0-cp312-abi3-manylinux_2_28_aarch64.whl` (about 410 kB with the filter). It was smoke-tested in a `python:3.12-slim` linux/arm64 container under docker: 200 filter ticks of `side_peekaboo` give the same outputs as on the Mac (max difference 1e-16). Nothing has been installed on a robot; timing on the CM4 is still to be measured (ticket A2/A6).

## Extend `reachy_mini_rust_kinematics`, or ship a separate wheel?

I only looked at the installed wheel (v1.0.3), not its source repository, so this is a judgement from how it is packaged, not a review of its code.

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
| `glue.py` | builds the native objects from the Python geometry profiles and kinematics data; `run_native`, `NativeEnvelope` (re-exported from `reachy_collision/_native.py`, which the package uses) |
| `tests/test_native.py`, `tests/parity.py` | clearance: pytest and a verbose report |
| `tests/test_filter_native.py` | filter tests |
| `filter_parity.py`, `filter_parity_mac.txt` | filter parity over the library |
| `bench.py`, `bench_mac.json` | clearance timings (A3) |
| `bench_filter.py`, `bench_filter_mac.json` | filter timings per tick class |
| `simplify_head.py` | simplified head hull and its inward error (not adopted) |
