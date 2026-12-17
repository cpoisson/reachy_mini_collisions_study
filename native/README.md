# native/: head/shell clearance in Rust (ticket A3 prototype)

A small Rust library, exposed to Python with PyO3, that returns the signed distance between the Reachy Mini head and its shell. It is the same quantity `common.py` computes today with coal and the coarse convex meshes, but about 3-4x faster per call and callable in batch. Findings apply to one robot with one shell.

## What it does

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
pip install maturin pytest "reachy_mini[placo_kinematics]==1.15.1" scipy   # see ../requirements.txt
cd native && maturin develop --release
python -m pytest tests -q            # parity + witness/normal + input checks
python tests/parity.py 4000          # verbose parity report
python bench.py                      # timings, writes bench_mac.json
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

This gives `reachy_collision_native-0.1.0-cp312-abi3-manylinux_2_28_aarch64.whl` (about 330 kB). It was smoke-tested by installing it in a `python:3.12-slim` linux/arm64 container under docker and running one query. Nothing has been installed on a robot; timing on the CM4 is still to be measured (ticket A2/A6).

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
| `src/lib.rs` | the library (core in plain Rust, PyO3 wrapper) |
| `glue.py` | builds the native object from `common.py`'s coal meshes |
| `tests/test_native.py`, `tests/parity.py` | pytest and a verbose report |
| `bench.py`, `bench_mac.json` | Mac timings |
