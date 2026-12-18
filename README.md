# Reachy Mini head/shell collision study

**Every animation played on a Reachy Mini should be safe and stay expressive, without its author having to think about it.** ([vision](docs/vision.md))

Some Reachy Mini animations bang the head against the body shell, knock the Stewart rods on the lip of the opening, or scrape the shell on the way down. This study measures the problem on a real robot, compares ways to prevent it within the robot's compute budget, and builds a filter that changes the motion as little as possible.

Community project, not affiliated with or endorsed by Pollen Robotics. Reachy Mini, its design files, daemon and libraries are Pollen Robotics' work; what this study adds is listed [below](#prior-work-at-pollen-and-what-this-study-adds).

- **The deck:** <https://charlespoisson.com/reachy_mini_collisions_study/> (interactive slides, 3D views of the head and shell; online once Pages is enabled, or run it locally, see [The deck](#the-deck)).
- **The package for apps:** `reachy-mini-safeshell` lives in its own repository, [cpoisson/reachy-mini-safeshell](https://github.com/cpoisson/reachy-mini-safeshell), which builds and releases it. This repository builds and publishes no package: `reachy_mini_safeshell/` here is the study's copy of its first version, kept for the study's tests.
- **The decisions and why:** [docs/decisions/](docs/decisions/index.md). All the docs: [docs/index.md](docs/index.md).
- **Key docs:** [filter v2](docs/filter_v2.md), [Stewart rods](docs/stewart_rods.md), [daemon integration](docs/daemon_integration.md), [report on the coarse collision meshes](docs/upstream/collision_model_report.md) (draft, being shared with Pollen), [plan and safety rules](docs/plan.md), [lab notebook](docs/dev_notes.md).

## Who this is for

| You are | You want to | Go to |
|---|---|---|
| A Reachy Mini user or app developer | know whether a move hits the shell, and protect your app | the [animation checker](docs/animation_checker.md) (`reachy-collision-check <move>`), then the [package](https://github.com/cpoisson/reachy-mini-safeshell) |
| A Pollen Robotics engineer | see the differences we measured between the coarse collision meshes and the visual meshes, and how a check fits the daemon | the [mesh report](docs/upstream/collision_model_report.md), [daemon integration](docs/daemon_integration.md), [DR-0005](docs/decisions/0005-integration-positions.md) |
| Interested in the method | know what was tried, measured and decided | the [deck](https://charlespoisson.com/reachy_mini_collisions_study/), the [decisions](docs/decisions/index.md), the results below |

## In short

- **Contact is lateral, on the rim,** and depends on tilt, x/y shift and yaw together; the Stewart rods also hit the lip. No low-dimensional envelope (table, cone, plane) holds.
- **The check:** the exact distance (GJK/EPA) between the convex head hull and convex shell pieces, about 1 % of a tick on the robot's CM4, estimated from the Mac ([DR-0001](docs/decisions/0001-gjk-on-convex-pieces.md)).
- **The robot lags its targets** by 20–57 ms, so the filter checks the pose the robot will reach, not only the command ([DR-0003](docs/decisions/0003-predict-the-lag.md)). The rods get a cheap second test and may not approach the lip fast ([DR-0004](docs/decisions/0004-rods-as-a-second-step.md)).
- **Filter v2, on the robot:** in Python, with the coupled tracking model (PR #45), it removed or reduced the contacts on the moves the operator retested, with light touches left that the operator accepted for now. What was validated where is in the table below.
- **Filter v2, native (Rust) port:** offline only. On a standalone bench on the CM4 beside an idle daemon (motors on), it costs 6.1–6.8 ms p99 per tick against a 5 ms target ([filter v2](docs/filter_v2.md)).
- **Proposal to Pollen:** a hook in the daemon just before the IK, so that, once enabled, every app's pose commands are protected without changing the app; joint-space commands skip the IK and need a last check before the motors, not built yet ([daemon integration](docs/daemon_integration.md)).
- Every finding comes from **one robot with one shell**, and nothing is held out: the margins are fitted on the labels they reproduce.

## What has been validated on the robot

| | what | evidence |
|---|---|---|
| **Validated on the robot** | Python filter v2, full mode, with the coupled tracking model and the head approach-speed rule (PR #45) | Operator retests at 1×, 2026-12-18: side_to_side_sway perfect; side_peekaboo, dance2 and dance3 with light touches, accepted by the operator for now ([session](docs/operator_session_2026-12-17.md)). Earlier Python v2 versions were retested on fear1, headbanger_combo and lonely1 (OK), mini-deep-sleep (perfect), waiting (a slight tremor) and helpful1 (still touches a little). |
| **Offline only** | the native (Rust) causal filter v2, which still uses the earlier lag models (#44); the app filter (`SafePoseFilter`, filter v1 on rim60 at 3 mm); the six limit sweeps, not yet played | [filter v2](docs/filter_v2.md), [live UI](docs/live_ui.md) |
| **Never run on the robot** | the daemon hook | run in Pollen's mockup simulation only ([daemon integration](docs/daemon_integration.md)) |

## Prior work at Pollen and what this study adds

The study is offline against the URDF collision geometry (reachy_mini 1.15.1), plus labelled real-world runs on a robot. The daemon (1.15.1) uses `AnalyticalKinematics` (Rust) with no collision check: only relative head-body yaw (65°) and body yaw (160°) are clamped. The optional Placo engine (`--kinematics-engine Placo --check-collision`) has a self-collision constraint on simplified primitives.

Already provided by Pollen in [reachy_mini](https://github.com/pollen-robotics/reachy_mini) and its libraries:

- The URDF with the coarse collision meshes (`descriptions/reachy_mini/urdf/assets/collision/coarse`): one convex hull for the head and 7 convex shell blocks with gaps between them. Their placement is in a commented-out block of `robot_simple_collision.urdf`.
- `AnalyticalKinematics` ([reachy_mini_rust_kinematics](https://pypi.org/project/reachy-mini-rust-kinematics/), Rust) with the yaw limits: 65° relative to the body, 160° for the body.
- Holding the previous joints when IK fails.
- The motor joint limits (the URDF limits, `hardware_config.yaml`).
- The Placo engine option with a self-collision check on simplified shapes (`--kinematics-engine Placo --check-collision`, `robot_simple_collision.urdf`). Placo itself is a separate open-source library that the daemon can use.
- The `gravity_compensation` mode, accepted only with the Placo engine.
- The MuJoCo model (`descriptions/reachy_mini/mjcf/reachy_mini.xml`), which uses the same collision meshes.
- The [emotions library](https://huggingface.co/datasets/pollen-robotics/reachy-mini-emotions-library) and the dances library ([reachy_mini_dances_library](https://pypi.org/project/reachy-mini-dances-library/)).
- Face tracking and speech wobble, added by the daemon after `set_target`.
- The conversation app and its speech-driven gestures.

Added by this study:

- 13 runs labelled hit or no hit on a real robot (one robot, one shell), in `data/played_2026-12-16/`, and the operator's before/after labels of 2026-12-17 ([session](docs/operator_session_2026-12-17.md)).
- The finding that contact is lateral, on the rim, and depends on tilt, position and yaw together.
- Measured costs of the options on the CM4 (`results/bench_robot.json`).
- The evaluation of GJK on Pollen's meshes as a per-tick check.
- The comparison of strategies, including the improved cone (`tilt_cone_v2.py`).
- The library-wide impact study (`presentation/build_assets.py`).
- The reference filter: projection, safety slack, one acceptance gate, path check ([docs/filter_b2a.md](docs/filter_b2a.md)).
- Filter v2: lag prediction, look-ahead, regional margins, the Stewart rods and their approach-speed rule, a gentle approach for retract poses ([docs/filter_v2.md](docs/filter_v2.md), [docs/stewart_rods.md](docs/stewart_rods.md)).
- The native (Rust) filter with its CM4 timings, and the first version of the `reachy-mini-safeshell` package (now in [its own repository](https://github.com/cpoisson/reachy-mini-safeshell)).
- The margin calibration plan (`docs/plan.md`, `record_limits.py`).
- The animation checker ([docs/animation_checker.md](docs/animation_checker.md)).
- The refined rim geometry (`geometry/`, `rim60`) and a [report](docs/upstream/collision_model_report.md) on the differences we measured between the coarse collision meshes and the visual meshes. Those collision meshes are commented out in Pollen's `robot_simple_collision.urdf`; the report is a draft, being shared with Pollen.
- The safety protocol for physical tests (`docs/plan.md`).
- The integration proposals: a daemon hook patch (`upstream/`, [docs/daemon_integration.md](docs/daemon_integration.md)) and the [integration review](docs/review_integration_options.md).

## Real-world labels (13 moves, observed contact)

The moves were played at normal speed through the daemon's recorded-move endpoint (`side_peekaboo` through the SDK), with no tracking and no wobble. Present state was logged at about 25 Hz. The data is in `data/played_2026-12-16/` and the recorder is `play.py`.

Clearance is the minimum over present (measured) poses in the rotating body frame. A move is flagged when clearance < margin.

| move | observed | mesh model [mm] | Placo primitives [mm] | mesh @3 mm | mesh @5 mm |
|---|---|---:|---:|---|---|
| dying1 | **HEAVY hit** | −6.8 | −9.6 | flag ✔ | flag ✔ |
| dance2 | **hit** | −1.7 | −3.7 | flag ✔ | flag ✔ |
| dance3 | **hit** | −1.1 | −4.1 | flag ✔ | flag ✔ |
| side_peekaboo | **slight hit** | −0.2 | −2.9 | flag ✔ | flag ✔ |
| fear1 | **hit** | 3.5 | 2.0 | pass ✘ (false-safe) | flag ✔ |
| lonely1 | **hit** | 0.7 | 0.0 | flag ✔ | flag ✔ |
| curious1 | no hit | 12.7 | 3.3 | pass ✔ | pass ✔ |
| amazed1 | no hit | 15.8 | 15.9 | pass ✔ | pass ✔ |
| downcast1 | no hit | 7.5 | 1.4 | pass ✔ | pass ✔ |
| welcoming2 | no hit | 9.9 | 8.2 | pass ✔ | pass ✔ |
| relief1 | no hit | 7.4 | 10.0 | pass ✔ | pass ✔ |
| waiting | no hit | −4.8 | −1.3 | flag ✘ (false-unsafe) | flag ✘ |
| proud3 | no hit | 8.0 | 6.0 | pass ✔ | pass ✔ |
| **correct** | | | | **11/13** | **12/13** (Placo primitives: 10/13) |

With a 5 mm margin the mesh model catches all 6 hits and passes 6 of the 7 no-hits. The 6D mesh table gives the same verdicts. The remaining error is `waiting` (z −46 mm, pitch +31°, x −23 mm). That is the low, back region around the sleep pose, where the robot physically rests: the mesh model reads −5.9 mm at the SDK sleep pose. So the coarse meshes are about 5 mm conservative there. In the head-up + roll region (fear1) they are at least 3.5 mm optimistic. One global margin cannot be both tight and correct everywhere. This is what the hand-guided calibration below is for. Per-frame details, including the worst frame, the max-|roll| frame and the min-z frame, are in `results/real_eval_m{3,5}.txt`.

**On commanded targets.** The table above uses measured poses. The same runs also logged the commanded head pose, but not the commanded body yaw (`target_body_yaw` is null in every frame). An earlier version of `real_eval.py` silently used the measured body yaw instead. It now takes the body yaw from `target_head_joints[0]`, which is the first output of the daemon's IK (the `yaw_body` joint, after automatic body yaw). We checked that index: running the IK on the logged target pose with that yaw reproduces the logged Stewart joints (median error per run at most 0.9°), better than with the measured yaw (up to 1.3°) or a zero yaw (up to 8.5° on the runs that turn the body). The remaining error comes from the pose and the joints being logged at slightly different instants. Frames without it would be marked missing and left out; none of the 13 runs has one.

| move | observed | target [mm] | measured [mm] |
|---|---|---:|---:|
| dying1 | **HEAVY hit** | −37.9 | −6.8 |
| dance2 | **hit** | −4.8 | −1.7 |
| lonely1 | **hit** | −3.6 | 0.7 |
| dance3 | **hit** | −3.3 | −1.1 |
| side_peekaboo | **slight hit** | −2.2 | −0.2 |
| fear1 | **hit** | 7.9 | 3.5 |
| waiting | no hit | −4.7 | −4.8 |
| downcast1 | no hit | 7.9 | 7.5 |
| relief1 | no hit | 8.7 | 7.4 |
| welcoming2 | no hit | 10.0 | 9.9 |
| proud3 | no hit | 10.5 | 8.0 |
| curious1 | no hit | 11.7 | 12.7 |
| amazed1 | no hit | 15.5 | 15.8 |

The correction moves target clearances by at most 0.5 mm (curious1, which turns its body by up to 61°). It does not create a separation: fear1 (a hit) and downcast1 (a no-hit) both read 7.9 mm on their targets, and relief1 8.7 mm. No single margin on targets catches fear1 without also flagging downcast1. On targets, the hits other than fear1 already penetrate the coarse meshes. fear1 is caught on measured poses only, where it overshoots its target by about 4 mm of clearance. Details are in `results/real_eval_m{3,5}.txt`.

**What drives contact.** The labels show combined tilt, not roll alone or z alone. lonely1 hits at roll 23° + pitch 23°. amazed1 (roll 29.5°, pitch 5°) and waiting (pitch 31°, roll 1°) do not. Relative yaw is not the driver: curious1 reaches 50° relative yaw without contact.

`tilt_cone.py` tests a pure tilt cone θ_max(tilt direction, z) taken from the mesh model at x = y = yaw = 0. It gets only 8/13. It wrongly flags downcast1 and waiting, whose head is shifted back (x −17 / −23 mm), which buys room when pitching down. It misses dance2, dance3 and fear1, which carry lateral or forward offsets. The boundary is cone-like in (roll, pitch, z), but x/y shift it by several degrees. A tilt-cone formula would need at least an x term, and its constants should come from measured contacts.

## Results

### Cost per call (single thread, Python, includes pose conversion)

Mac = Apple M2 Pro. Robot = Raspberry Pi CM4 (Cortex-A72), measured under the live daemon load with `nice -n 19`. Values are medians, with p99 in `results/bench_*.json`.

| candidate | Mac | robot | % of 20 ms tick (robot) | memory |
|---|---:|---:|---:|---:|
| a. Placo IK + self-collision constraint | 265 µs | **3.64 ms** | 18 % | – |
| a+. same + `compute_collision` | 459 µs | 6.30 ms | 31 % | – |
| b. Analytical Rust IK (already paid) | 3.1 µs | 39 µs | 0.2 % | – |
| exact coal distance, Placo primitives | 21 µs | ≈0.27 ms (scaled ×13) | 1.4 % | – |
| exact coal distance, coarse meshes | 31 µs | ≈0.40 ms (scaled ×13) | 2 % | 0.1 MB |
| c. 6D table, multilinear (pure Python) | 38 µs | 294 µs | 1.5 % | 33 MB int16 |
| c. 6D table, conservative nearest-cell | 3.5 µs | 31 µs | 0.15 % | 33 MB (+33 MB cell-min) |
| c. 4D table (z, roll, pitch, yaw), multilinear | 10 µs | 87 µs | 0.4 % | 0.4 MB |
| c. projection, 6D, 8 bisections (unsafe ticks only) | 333 µs | 2.6 ms | 13 % | – |
| d. capsule + 900 shell spheres (numpy) | 30 µs | 320 µs | 1.6 % | 20 KB |
| e. MLP 4-64-64-1 forward (cost only) | 6.5 µs | 75 µs | 0.4 % | 20 KB |
| plane filter: lowest head-hull vertex (32 v) vs a shell plane ([review](docs/review_integration_options.md)) | 5.3 µs | ~60 µs (est.) | 0.3 % | 1 KB |
| GJK: full head hull vs 7 convex shell pieces ([review](docs/review_integration_options.md)) | 16 µs | ~180 µs (est.) | 0.9 % | 0.1 MB |

Robot/Mac ratio ≈ 8–14×. Placo, coal, rust-kinematics and numpy all have aarch64 wheels.

### Accuracy vs mesh ground truth

Real-motion frames: all 88 emotions + all dances at 50 Hz, 36,815 frames. Margin 5 mm. δ is a safety offset calibrated on an independent random set for zero false-safe.

| candidate | δ | false-safe (motion) | false-unsafe = range lost (motion) | false-safe / false-unsafe (random) |
|---|---:|---:|---:|---:|
| 6D table x8,y10,z5,r5,p5,yaw5 multilinear | 0.34 | **0.00 %** | **0.9 %** | 0.01 % / 6.1 % |
| same, nearest-cell (cell min) | 0 | 0.00 % | 18.7 % | 0 / 59.7 % |
| 6D roll/pitch/z-prioritised x8,y20,z2.5,r2.5,p2.5,yaw10 | 0.72 | 0.00 % | 1.4 % | 0 / 9.4 % |
| 5D (x,z,r,p,yaw; y bounded ±40) @3 mm | 0.46 | 0.00 % | 2.0 % | 0 / 20.9 % |
| 4D (z,r,p,yaw; x,y bounded) @3 mm | 0 | 0.00 % | **68.9 %** | 0 / 85.7 % |
| capsule + spheres proxy (mesh) | 0 | 0.00 % | 19.6 % | 0 / 67.8 % |
| capsule + spheres proxy (Placo primitives, vs primitives) | 0.06 | 0.00 % | 0.05 % | 0 / 1.5 % |
| plane filter, 32-vertex hull (plane calibrated at z = 131.6 mm) | – | 0.00 % | **84.6 %** | 0 / 93.8 % |
| GJK full head hull vs 7 shell pieces | 0.04 | 0.00 % | **0.05 %** | 0 / 0.7 % |

Real labels at a 5 mm margin: plane filter 6/13 (9/13 at best when fitted to the labels); GJK full hull 12/13, like the 6D table. Contact is lateral, against the inner rim wall, not under the head (see the [plane-filter evaluation](docs/review_integration_options.md#plane-filter-evaluation)).

Clearance sensitivity near the envelope (median |∂d/∂q|, mesh): z 0.79 mm/mm, roll 0.56 mm/°, x 0.56 mm/mm, pitch 0.32 mm/°, yaw 0.23 mm/°, y 0.09 mm/mm (`results/sensitivity.json`). Roll, z, pitch and x dominate. x cannot be bounded away. A 4D table that takes the worst case over x/y loses most of the usable range. Shifting resolution from yaw/y to roll/pitch/z did not help: the uniform 5 mm/5° grid with multilinear interpolation is already within 0.34 mm.

**Projection quality** (`results/project_simple.txt`, per-tick filter on the suspect moves): no output ever penetrates. Gradient projection on the table slides along the boundary: max deviation from the request was 2–8 mm / 3–6.5° on most moves (up to 22 mm / 19° on dying1, 15 mm on waiting). Bisection back toward the last safe output sticks to the boundary, up to 26 mm / 40° away.

### Speech gestures (conversation app v1.3.1, first 3 s, `results/gestures.txt`)

- **Neutral anchor:** only helpful1 is below 3 mm (1.2 mm, relative yaw 48° + roll 16°). amazed1 (|roll| 27°) and fear1 (|roll| 23° on target) keep 15.4 mm and 7.2 mm on their targets. downcast1, welcoming2 and relief1 keep 7.9 / 9.9 / 8.7 mm.
- **Face-tracking anchor** (pitch +10°, yaw ±20°): grateful1, loving1, amazed1, downcast1, irritated1, welcoming2, helpful1, relief1 and resigned1 are flagged. Their tilt adds onto the anchor tilt.
- **Worst-case speech wobble** (all axes at full amplitude, an upper bound) takes 10–20 mm more and flags almost every gesture.
- **Measured vs target:** in the played runs, the measured pose exceeded the target (fear1 roll −31.6° measured vs −23° target; downcast1 pitch 33° vs 22.5°). Checks on targets alone underestimate contact risk.

## Verdict

- **Compute is not the discriminator.** Everything except Placo costs ≤2 % of a tick on the CM4. Placo IK + collision costs 18–31 % of the tick and only models the shell with four primitives. Those primitives disagree with reality (downcast1 and waiting are falsely flagged; overall 10/13 at 5 mm).
- **The table is the cheapest option only in its nearest-cell form** (31 µs on the robot), and that form loses 19 % of real motion. The accurate form needs all 6 dims (multilinear, 33 MB, 294 µs in pure Python). That is no faster than an exact coal distance on the coarse meshes (≈0.4 ms), which needs no table, no δ and no rebuild when the geometry is calibrated.
- **Recommendation (updated after the [integration review](docs/review_integration_options.md)):** GJK between the full head hull and the 7 convex shell pieces is the cheapest accurate check measured: 16 µs on the Mac, about 1 % of a tick on the CM4 (estimated), 0.05 % range lost. More generally: run an exact mesh distance on the final pose (after tracking and wobble), with a 5 mm margin plus region-wise calibration from hand-guided contacts. Use the 6D table, 5 mm/5° grid with multilinear interpolation, only if a native (Rust) implementation is wanted for projection. Each bisection or gradient step is then sub-µs, and the table is a pure function of the calibrated model.

## Core library and filters

`reachy_collision/` is an installable package (`pip install -e .`) that holds what the study converged on:

```python
from reachy_collision import Envelope
env = Envelope("pollen-coarse")             # geometry profile, pinned by env.pin (mesh hash + reachy_mini version)
c = env.clearance(head_pose, body_yaw)      # world head pose (4x4) and the body yaw the IK uses
c.signed_mm, c.witness_head, c.witness_shell, c.normal, c.piece
```

The clearance is the signed distance between the head hull and the shell pieces: GJK when apart, EPA penetration depth when they overlap, with a bounding-sphere broad phase per piece. It matches the study's reference to within 0.001 mm. Geometry profiles are pluggable: `pollen-coarse` is the default, `rim60` (the refined rim pieces and exact head hull of `geometry/`) is built in for comparison, and another profile can be registered or loaded from a directory with a `profile.json` manifest. The geometry and kinematics of reachy_mini 1.15.1 and 1.16.0 are identical ([diff](docs/geometry_diff.md)).

`reachy_collision.filter` is the Python reference filter (B2a): safety slack, projection, the daemon's automatic body yaw, one acceptance gate with a segment check, hold-last-safe fallback, a speed limit (never faster than the request, plus a small release floor), a release ramp, fail-safe enforce mode and a log mode. Design and results are in [docs/filter_b2a.md](docs/filter_b2a.md). In short:

- No move that starts outside the margin ever goes below it, on the 13 runs and the 107 library moves, at 5 mm and at 8 mm.
- The output never moves faster than the request at the same tick, except for a release floor of 25 mm/s and 30°/s, which shrinks near the shell.
- Confirmed no-hit moves other than `waiting` are touched on 7.5 % of ticks at 5 mm. This happens only around frames where the request is unreachable or saturates a joint (the unfiltered robot jumps there), with p99 deviations of 3.8 mm and 7.6°.
- fear1 is barely changed because its targets keep 7.9 mm. Its contact came from overshoot, which a margin on targets does not cover.
- Pollen's retract poses read about −4.5 mm on the coarse meshes and −0.8 to −1.8 mm on rim60. Without the allowlist hook, the filter holds them away (up to 14–25 mm with the coarse meshes, 6–12 mm with rim60 at 3 mm).
- In Python on a Mac, a median ordinary tick costs about 140 µs (280 µs with rim60). Ticks spent near the boundary reach several milliseconds.

Filter v2 and the native port are described in [docs/filter_v2.md](docs/filter_v2.md); the package's API in [its repository](https://github.com/cpoisson/reachy-mini-safeshell).

`demo/s0/` holds the prefiltered trajectories for the S0 robot demo (8 mm margin), with the requested versions for comparison.

Live operator console: `python -m demo.live_ui --url http://<robot-ip>:8000` plays a move original, filtered, or both at 1× (`--advanced`: live thresholds, a clearance plot, contact labelling) ([docs/live_ui.md](docs/live_ui.md)).

## Manual limit sampling vs model calibration

The tools that touch the robot are for a supervised operator in front of it. Follow the [safety rules for physical tests](docs/plan.md#safety-rules-for-physical-tests): never replay a known hit unfiltered, and support the head before torque is cut.

The planned method has three steps:
1. Hand-guide the head in gravity-compensation mode and record contact poses.
2. Verify slowly at the limits.
3. Only then, and only if needed, verify dynamically.

Reachy Mini's head is a Stewart platform: 6 coupled motors produce one 6-DoF pose, so there are no independent joint ranges to sweep. Each touch gives one point on a 5-dimensional contact surface in (x, y, z, roll, pitch, relative yaw). A few dozen hand-sampled points cannot tabulate that surface. They are used to **calibrate** the geometric model instead: they measure where the mesh is optimistic or conservative and set the margin per region. The model then supplies the full boundary.

- `record_limits.py record`: checks that no app or move is running, then requests `gravity_compensation`. In 1.15.1 that mode needs the daemon to run with `--kinematics-engine Placo`; otherwise it is refused (409), and `--allow-disabled` switches to torque off, so support the head. The script polls `/api/state/full` at 20 Hz into JSONL; pressing `c` tags a contact and `n` a near-contact. It sends no motion.
- `record_limits.py compare contacts.jsonl`: prints the mesh and primitive clearance at each tagged pose, the model optimism, and a suggested margin.
- `verify_slow.py boundary` (step 2): slow min-jerk gotos (≥2 s per segment), one parameter at a time, toward the table boundary minus `--stop-mm`, at 50/75/90/100 % of the way.
- `verify_slow.py replay_suspects`: replays the labelled and suspect moves at 0.25×, 0.5× and 1×.
- Both modes are dry-run unless `--execute` is given. They refuse to run if an app or move is active or the motors are not `enabled`, log present-vs-target state, and go back to neutral on Ctrl-C. Present-vs-target joint error is logged only as a secondary contact hint, because tracking lag confounds it.

## Reproduce

```sh
uv venv -p 3.12 .venv && . .venv/bin/activate
uv pip install -r requirements.txt     # pins urdfdom/tinyxml2 so placo 0.9.14 imports
python check_model.py                  # frame conventions; primitive clearance == pinocchio; Rust IK == Placo IK
python trajectories.py                 # all emotions (HF rev 1e0cb803…) + dances -> results/trajectories.npz
python sensitivity.py
./build_all.sh                         # tables (~10 min on 10 cores; 6D mesh table 108 s, 33 MB, not committed)
python fit_proxy.py --model simple && python fit_proxy.py --model mesh
python evaluate.py --model mesh --margin 5 --only x-y-z
python real_eval.py --margin 5 --mesh-delta 0.34   # 13 labelled real-world moves
python gestures_eval.py && python tilt_cone.py && python project_eval.py
python tilt_cone_v2.py                  # closed-form cones with x, y, yaw terms -> results/tilt_cone_v2.txt
python fit_plane.py --n 32 && python fit_plane.py --n 70 && python plane_eval.py --margin 5   # plane-filter review
OMP_NUM_THREADS=1 python bench.py --json results/bench_mac.json
./robot_bench.sh                       # optional: CPU-only bench on the robot in a throwaway /tmp venv, cleaned afterwards
uv pip install -e . pytest && HF_HUB_OFFLINE=1 python -m pytest   # core library and filter tests
HF_HUB_OFFLINE=1 python filter_b2a.py --margin 5 && HF_HUB_OFFLINE=1 python filter_b2a.py --margin 8
HF_HUB_OFFLINE=1 python export_s0.py --margin 8                     # demo/s0/
```

Conventions: the SDK world frame is x forward, y left, z up; positive yaw turns the head left. A pose relative to the body is `Rz(-body_yaw) @ T_world`. The shell colliders hang off `yaw_body`, so only relative yaw matters. The ground-truth models are (1) the Placo primitives from `robot_simple_collision.urdf` (head cylinder r 49 mm vs 2 discs + 2 boxes) and (2) the coarse convex meshes from `assets/collision/coarse` (commented out in the URDF).

## Caveats

- **Mesh fidelity:** the meshes are about 5 mm conservative around the sleep/rest pose and at least 3.5 mm optimistic in head-up + roll. They need calibration with hand-guided contacts.
- **Recorded data:** emotion recordings are targets. Many of them penetrate the model shell (dying1 −38 mm), so they are not physically feasible poses.
- **Joint limits:** "unreachable" here means the URDF joint limits are exceeded. The daemon does not reject those poses; the motor limits clamp them.
- **Projection:** projection works in Euler space with a 1 mm ≈ 1° metric. It is not checked for IK reachability, and gradient steps can fail near table edges (there is a bisection fallback).
- **x/y coupling:** x shifts the tilt limit by several degrees. Keep x in any reduced model.
- **Robot benchmarks:** these were taken under live daemon load. The exact-coal robot numbers are scaled from the Mac, not measured.

## Integration

Three positions ([DR-0005](docs/decisions/0005-integration-positions.md)): the package in the app now; a hook in the daemon between face tracking and speech wobble and the IK, the main proposal to Pollen ([docs/daemon_integration.md](docs/daemon_integration.md), `upstream/*.patch`); and a last check on joint targets before the motors. Enforce mode fails safe, log mode fails open ([DR-0006](docs/decisions/0006-enforce-fail-safe-log-fail-open.md)).

## Future work

Two-rate architecture: a validated-pose safety tier at ≤50 Hz and an interpolation-only tier at ~100 Hz. See [docs/future_work.md](docs/future_work.md). Open tickets are in the [issues](https://github.com/cpoisson/reachy_mini_collisions_study/issues).

## Files

| file | role |
|---|---|
| `reachy_collision/`, `pyproject.toml` | core library (clearance, geometry profiles, frames, kinematics, moves), the reference filter and filter v2; installed in development mode, never published |
| `reachy_mini_safeshell/` | the study's copy of the first version of the `reachy-mini-safeshell` API, for its tests; the package is developed and released in [cpoisson/reachy-mini-safeshell](https://github.com/cpoisson/reachy-mini-safeshell) |
| `native/` | Rust port of the check and the filters (PyO3 extension, built locally with `pip install ./native`), parity and cascade checks |
| `upstream/`, `docs/upstream/` | daemon hook patches and the draft report to Pollen |
| `geometry/` | refined rim pieces, exact head hull, comparison with Pollen's meshes (CC BY-NC-SA, see its LICENSE.md) |
| `filter_b2a.py`, `export_s0.py`, `tests/` | offline filter evaluation, S0 demo export, golden and behaviour tests |
| `demo/` | S0 prefiltered trajectories and the live operator console (`demo/live_ui.py`) |
| `safety/`, `stop_now.py`, `record_limits.py`, `verify_slow.py` | robot safety tooling and procedures (operator only) |
| `tools/` | lag model, whole-move optimisation, rod and v2 evaluations, daemon simulation |
| `common.py`, `motions.py` | geometry (coal), Rust IK reachability, pose conventions, motion loaders |
| `envelope.py` | runtime candidates (table, proxy, hull/plane filter, projection) |
| `fit_plane.py`, `plane_eval.py` | plane-filter proposal: reduced head hull, shell half-spaces, evaluation |
| `build_table.py`, `build_all.sh`, `fit_proxy.py` | precompute |
| `evaluate.py`, `real_eval.py`, `gestures_eval.py`, `tilt_cone.py`, `tilt_cone_v2.py`, `project_eval.py`, `sensitivity.py`, `check_model.py` | analysis |
| `bench.py`, `robot_bench.sh` | timing |
| `data/` | labelled real-world runs (`played_2026-12-16/` with `play.py`) and the operator's labels |
| `results/` | text/JSON outputs, small proxies; tables are rebuilt by `build_all.sh` |
| `presentation/` | the deck, published by `.github/workflows/pages.yml` |
| `docs/` | vision, plan, decisions, method notes and the lab notebook ([index](docs/index.md)) |

## Versions

The study follows [semantic versioning](https://semver.org): a minor version (1.1.0) for new results or methods, a patch (1.0.1) for fixes and corrections. Each version is a git tag `vX.Y.Z` with a GitHub release, and [CHANGELOG.md](CHANGELOG.md) says what changed. Cite it with [CITATION.cff](CITATION.cff). The package is versioned and released from its own repository.

## The deck

`presentation/` is published to GitHub Pages on every push to `main` that changes it, at <https://charlespoisson.com/reachy_mini_collisions_study/>, once Pages is enabled for the repository with GitHub Actions as its source (until then the deploy is skipped; after enabling it, run the `pages` workflow once from the Actions tab). To run it locally: `python3 -m http.server -d presentation 8000`, then open <http://localhost:8000/> ([presentation/README.md](presentation/README.md)).

## Licence

- Code, documentation and data produced by this study: [Apache 2.0](LICENSE).
- Meshes and mesh-derived data copied or derived from Pollen Robotics' Reachy Mini design files (the `geometry/` meshes and fit data, `presentation/assets/visual/`, `presentation/assets/data/geometry.json`, and the files listed in [results/LICENSE.md](results/LICENSE.md)): CC BY-NC-SA (version not stated by Pollen; 4.0 assumed pending confirmation), following Pollen Robotics' licence for its hardware design files. See [geometry/LICENSE.md](geometry/LICENSE.md), [presentation/assets/visual/LICENSE.md](presentation/assets/visual/LICENSE.md) and [presentation/assets/data/LICENSE.md](presentation/assets/data/LICENSE.md).
- Motion data from the `pollen-robotics/reachy-mini-emotions-library` dataset and from Pollen's [dances library](https://github.com/pollen-robotics/reachy_mini_dances_library) (the recorded and filtered moves in `data/`, `demo/s0/`, `presentation/assets/`): Apache 2.0, as published by Pollen Robotics.
- The Archivo font in `presentation/assets/fonts/`: SIL Open Font License, see `OFL.txt` there.

