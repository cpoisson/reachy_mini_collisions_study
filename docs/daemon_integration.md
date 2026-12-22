# Plugging safeshell into the reachy_mini daemon (E1)

**Deployment: no-go for now.** This page documents the prototype and its simulation results, not a deployment recipe. See [DR-0010](decisions/0010-defer-daemon-integration.md) for the CM4 timing and the late/gap replay blockers.

**Hook feasibility.** Pollen's daemon composes the final head pose in one function, `Backend.update_target_head_joints_from_ik`. That function adds face tracking and the speech wobble to the target, then calls IK. The function is the same in 1.15.1 and 1.16.0, and every pose-space command reaches the motors through it, from the control-loop thread only. A filter placed just before the IK call sees what the motors will be asked to do, offsets included. That is position (b): inputs → daemon (+tracking/wobble) → **safeshell** → IK → motors. The upstream change is 85 added lines in 3 files, with nothing removed, and the hook is off by default. It was run in Pollen's mockup simulation on a Mac, in log mode and then in enforce mode, with both versions. The robot was not used.

## Where the hook goes

| | 1.15.1 | 1.16.0 |
|---|---|---|
| Final pose composed, then IK | `daemon/backend/abstract.py:602` `update_target_head_joints_from_ik`: tracking blend `:627`, wobble `:641`, **IK `:644`** | `daemon/backend/abstract.py:431`: tracking `:456`, wobble `:470`, **IK `:473`** |
| Called by (control loop) | `robot/backend.py:244` (after `step_head_tracking()` `:238`), `mockup_sim/backend.py:110`, `mujoco/backend.py:243` | `robot/backend.py:246` (tracking `:240`), `mockup_sim/backend.py:110`, `mujoco/backend.py:243` |
| Pose-space commands | `set_target_head_pose` `abstract.py:650`, `set_target_body_yaw` `:665`; WS commands in `abstract.py:1747` (`process_command`) | `abstract.py:479`, `:494`; WS commands moved to `daemon/commands.py:178` |
| Joint-space paths (bypass IK) | `set_target_head_joint_positions` `abstract.py:682`, `goto_joint_positions` `:1026`→`:1079`, WS `set_head_joints` `:1752`, torque-on pin `robot/backend.py:348` | `abstract.py:511`, `:863`→`:916`, `commands.py:183`, `robot/backend.py:350` |
| Motor write (position (c) gate) | `robot/backend.py:203` `set_stewart_platform_position` in `_update` | `robot/backend.py:205` |

**Threads and rate.** The backend loop runs in its own thread, started in `Daemon.start`, at 50 Hz on the robot (`robot/backend.py:70`) and in the mockup (`mockup_sim/backend.py:71`). Targets are written without a lock by the asyncio threads (WebSocket, REST and `play_move` tasks). The IK and the hook run only in the loop thread, so the filter state needs no lock. On the robot, each tick first writes the joints computed on the previous tick, then reads the motors, steps tracking and runs IK, so a filtered pose reaches the motors one tick later. `ik_required` is set by every pose, body-yaw, offset or tracking update and is cleared only by the joint-space setters (`:692`/`:521`) and the torque setter (`:878`/`:715`). In practice IK, and therefore the hook, runs on every tick after the first pose target: 2,108 to 2,126 hook calls per run below, each matched by exactly one IK call.

**Automatic body yaw** is resolved inside IK: `AnalyticalKinematics.ik` calls the Rust `inverse_kinematics_safe` (`kinematics/analytical_kinematics.py:85`), which may change the body yaw to keep the head–body yaw within 65° and the body within 160°. The body yaw given to IK is a request. The filter has to resolve it with the same IK call before it checks clearance, and the native v1 filter does that.

## The patch

`experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch` (1.16.0) and `experiments/09_daemon_hook/upstream/daemon_pose_filter_hook_v1.15.1.patch` contain the same code, with context adapted to each version. Each applies cleanly with `git apply` to its tag and passes Pollen's ruff 0.12 configuration and mypy.

- `abstract.py`: a `PoseFilter` type, `(head_pose, body_yaw, monotonic_time) -> (head_pose, body_yaw)`, and `load_pose_filter("module:factory", mode)`. It adds `Backend.set_pose_filter(filter, mode)` and three lines before the IK call. In **log** mode the filter is called, its output is discarded and its errors are logged. In **enforce** mode the output goes to IK. A filter error raises `ValueError`, so the loop keeps the previous joints, as it already does when IK fails.
- `daemon.py` and `app/main.py`: `--pose-filter module:factory` and `--pose-filter-mode off|log|enforce` (default off). They are stored on `Daemon`, so the filter is installed again after a daemon restart. If the filter fails to load, the daemon start fails (state `error`). The daemon never runs without a filter it was asked to use. Checked with an unknown geometry profile.

The adapter is `reachy_collision/daemon_hook.py` (`make_filter`). It runs one step of the native v1 filter per tick, with IK, joint limits, clearance, projection, segment check and gate all in Rust, bounded by `max_queries=256`. Settings come from the environment: `SAFESHELL_PROFILE` (`pollen-coarse` or `rim60`; an unknown value refuses to start), `SAFESHELL_MARGIN_MM` (default 5) and `SAFESHELL_MAX_QUERIES`. It logs one summary line every 5 s and reseeds itself after a gap of more than 100 ms, which happens when a joint-space command stopped IK.

```bash
git apply experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch          # in a reachy_mini 1.16.0 checkout, then pip install -e .
pip install -e experiments/08_native_cost/                                    # reachy_collision_native (maturin)
reachy-mini-daemon --pose-filter reachy_collision.daemon_hook:make_filter --pose-filter-mode log
```

A second factory, `reachy_collision.daemon_hook:make_filter_v2_causal` ("v2-causal", `FACTORIES`), runs native Predictive clearance in its live (causal) mode: the lag-model prediction from the outputs already sent, the request extrapolated instead of read ahead, rim60 + exact head hull with the regional margins, the rods with the approach-speed rule, the cascade (a conservative bound before each GJK query), a 600-query cap and an optional deadline (docs/filter_v2.md "Native port"). Settings: `SAFESHELL_V2_CONFIG` (the shared parameter file), `SAFESHELL_MAX_QUERIES`, `SAFESHELL_DEADLINE_MS`, `SAFESHELL_EXTRAPOLATE`, `SAFESHELL_PIPELINE` (below). It reseeds after a gap of more than 100 ms, as Target clearance does. In enforce mode, a failure that leaves no accepted output to hold (a failed or unreachable seed, or a deadline overrun right after a reseed) makes the adapter raise. The hook then keeps the previous joints, and the request is never passed through. Log mode passes the request through, as before.

**Pipelined, opt-in (`SAFESHELL_PIPELINE=1`).** On the CM4 the causal filter costs 6.1–6.8 ms at p99 per tick, with a maximum of 10.6–13.6 ms, measured on a standalone bench beside an idle daemon (motors on), not as the hook in the control loop (`experiments/08_native_cost/results/v2_native_cm4_rodcascade.txt`, docs/filter_v2.md "Native port"). That is above the 5 ms the control loop can give it. Pipelined, the filter runs on a worker thread one tick behind the control loop:

- each call returns the output the worker computed for the previous call's request and hands the new request to the worker. The control loop only pays for the hand-over, and the filter has the whole 20 ms period;
- every command reaches IK one tick (20 ms) later. The lag model is time-invariant, so the delay shifts the predicted poses without changing them;
- enforce semantics are unchanged. Only outputs the filter accepted are returned, in the order it accepted them. A result that is not ready is not waited for: the last output is held, which is the case every gate check already covers, since the lag model predicts each candidate held. That tick's request is not filtered (`late` in the hook's records, counted in the summary line);
- the first call after a (re)seed runs the seed on the calling thread, as unpipelined, and the next call holds it. A step with nothing accepted to hold raises, as unpipelined; log mode passes the request through;
- the native step releases the GIL, so the worker does not hold up the daemon's threads.

Tests: `tests/test_daemon_hook.py` (the same outputs one tick later, a late result held, no unchecked output in enforce mode).

### v2-causal in the simulation (1.16.0, `experiments/09_daemon_hook/results/e1_daemon_sim_v2causal/report.txt`)

`experiments/09_daemon_hook/e1_daemon_sim.py run --filter v2-causal --pythonpath <native build>` plays the same scenario. The report gives clearances with Predictive clearance's own geometry (rim60) and the predicted measured pose (lag model) of the hook input and of what IK received.

Rerun with the cascade and the tail checks (docs/filter_v2.md "Native port"); the previous run (07151e0) is given in brackets.

- **Enforce, before → after.**
  - Target clearance: stream 1.1 → 6.4 mm, stream with offsets −4.1 → 7.0 mm, dying1 with wobble −44.7 → 6.0 mm.
  - Predicted head slack (≥ 0 keeps 3 mm above the region's contact level): stream −5.8 → +0.1, stream with offsets −8.4 → +0.1, dying1 with wobble −49.6 → −0.0 mm (−1.5 mm), idle +0.1 mm (−0.7 mm). Two things caused the −1.5 mm of the previous run. Mainly, the 600-query cap ran out and the held output was not re-checked against the lag dynamics. Secondly, the response peaks after the 140 ms horizon. The horizon is fixed, with the head checked up to 320 ms. The rerun no longer exhausts the cap, but the unchecked fallback itself remains: when a tick does run out of queries it still holds the last output without re-checking it, so a smaller `SAFESHELL_MAX_QUERIES` has no checked-hold guarantee. docs/filter_v2.md has the analysis. The remaining 0.05 mm comes from the hook assuming 50 Hz while the mockup loop ran at about 40 Hz.
  - Predicted rod criterion: never a predicted rod hit; dying1 with wobble +0.3 mm (+2.5 mm). The cap used to hold the head back, which kept the rods away as a side effect.
  - IK received exactly the hook output (0.000 mm, 1,923 ticks). In log mode it received the hook input unchanged (0.000 mm).
- **Loop rate and jitter.** Off mode ran at 38.3–39.9 Hz, log and enforce at 39.1–41.0 Hz. The interval sd was 3.2–3.9 ms and p99 29.5–30.0 ms in every mode. The maximum, 49–59 ms, is set when dying1 starts, in off mode too. The hook does not change the loop.
- **Hook cost.** It costs 0.9–1.7 ms per tick at the median and 2.0–4.5 ms at p99, with a maximum of 5.3 ms (before: 3.3–4.4 ms, 5.2–7.7 ms and 8.4 ms). The idle phase costs 21–53 µs, because steady-state ticks return the previous result. Offline the same filter costs 0.2 ms p50 and 0.9 ms p99. The daemon's figures are higher because of the control-loop thread, the Python wrapper and the Mac's load. On the CM4, `python -m reachy_mini_safeshell.bench` (no motion, no daemon) gives the filter's own cost; the knob measurements of 07151e0 are in `experiments/08_native_cost/results/v2_native_cm4_knobs.txt`.

### v2-causal pipelined in the simulation (1.16.0, `experiments/09_daemon_hook/results/e1_daemon_sim_v2pipelined/report.txt`)

`experiments/09_daemon_hook/e1_daemon_sim.py run --filter v2-causal --pipeline` plays the same scenario. The same build unpipelined is in `reference_unpipelined_report.txt` next to it. The mockup loop ran at about 44 Hz in both.

- **Loop rate and jitter.** Pipelined enforce ran at 43.6–44.1 Hz with an interval sd of 1.7–2.8 ms and p99 25.0 ms; unpipelined, 44.0–44.2 Hz, sd 1.8–1.9 ms, p99 24.9 ms. Off mode gives 43.6–43.9 Hz and sd 1.7–2.5 ms. The maximum interval is set when dying1 starts: 52 ms in off mode, 58–60 ms pipelined and 37 ms unpipelined. It is the daemon's own stall, as in the earlier runs (49–59 ms).
- **Hook cost on the control loop.** Pipelined, the call costs 22–33 µs at the median, 32–148 µs at p99 and 0.8 ms at most (the synchronous seed). Unpipelined, it costs 0.5–0.7 ms at the median and 0.7–1.6 ms at p99. The worker's step took 0.4 ms p50, 1.6 ms p99 and 1.9 ms max, with **no late tick** in 2,134 calls.
- **Clearance, enforce.** What IK received has the same target clearance pipelined and unpipelined: stream 6.4, stream with offsets 7.0, dying1 with wobble 6.0 and idle 7.5 mm. The predicted head slack / rod criterion of the IK input is +0.1 / +15.8, +0.1 / +14.0, −0.0 / +0.3 and +0.0 / +0.3 mm, against −0.1 mm on dying1 with wobble unpipelined. IK received exactly the hook output (0.000 mm). In the pipelined report, the hook's "in" clearance is that of the request one tick earlier. The idle row's −40 mm is the last dying1 request, returned on the first idle tick.

## Simulation run (Mac, `--mockup-sim --no-media`)

`experiments/09_daemon_hook/e1_daemon_sim.py run` starts the patched daemon on a private port, with mDNS off, telemetry off and a throwaway HOME. It plays the same scenario in off, log and enforce modes:

- a `set_target` stream at 50 Hz over `/ws/sdk`: a roll sweep of ±28° with the head 12 mm lower;
- the same stream with speech offsets sent through the daemon's own `set_speech_offsets` command, plus a face-tracking aim (pitch 10°, yaw 20°, weight 0.5) injected into the backend, because the mockup has no camera;
- `dying1` through the recorded-move REST endpoint, with a constant wobble offset;
- an idle constant target.

The results are in `experiments/09_daemon_hook/results/e1_daemon_sim_v1.15.1/report.txt` and `experiments/09_daemon_hook/results/e1_daemon_sim_v1.16.0/report.txt`.

- **The hook sees the offsets.** Between the raw `set_target` pose and the hook input, the tracking and wobble offsets reach up to 6.0 mm / 21° in the stream and 4.0 mm / 3° in dying1. In off mode the stream reaches −1.3 mm clearance only because of the offsets: it is +1.9 mm without them.
- **Enforce filters the IK input.** IK received exactly the hook output on every tick (0.000 mm difference, 2,123–2,126 ticks). Minimum clearance, before → after the filter: stream 1.9 → 5.0–5.1 mm, stream with offsets −1.3 → 5.0–5.1 mm, dying1 with wobble −40.6 → 5.2–5.6 mm. In log mode IK received the unfiltered pose (0.000 mm difference) and the clearance stayed at −41.5 mm on dying1.
- **Overhead.** The hook costs 27–66 µs per tick at the median, 87–777 µs at p99, and at most 1.3 ms (one 4.5 ms outlier, 1.16.0 log idle). The figures include the Python call, which is about 30 µs above the bare native step. The control loop has the same rate and jitter with and without the hook. Off mode: 43.2–43.8 Hz, interval sd 1.5–3.1 ms, p99 25.0–25.9 ms. Log and enforce: 42.9–44.1 Hz, sd 1.6–3.6 ms, p99 24.9–27.8 ms. Maxima of 47–83 ms occur in every mode, mostly when dying1 starts, so they come from the daemon or the Mac, not the hook. The mockup's `time.sleep` loop runs at about 43.5 Hz rather than 50 Hz on macOS, with or without the hook.
- On daemon start, the wake-up from the sleep pose begins inside the margin (−7.9 mm on the coarse meshes). The filter lets the head out with non-decreasing clearance, so it changes all 214 ticks of the first 5 s. The output stays below the margin (2.8 mm at least) until the head has left that region; the stream that follows was kept at 5.0 mm or more.

## What stays uncovered, and the risks

- **Joint-space paths** (`set_head_joints`, `goto_joint_positions`, the torque-on pin, `/ws/raw/write`) skip IK and the hook. Covering them is position (c): a gate on the joints at the motor write (`robot/backend.py:203`/`:205`), using FK and clearance. It needs a FK that is stateless or seeded from the present pose, plus a hold-or-slide policy in joint space. This is not done.
- **No move identity.** The hook does not know which move is playing, so the allowlist for retract poses (sleep, wake-up, `waiting`) cannot apply. The sleep and wake-up moves are slowed near the shell.
- **Seeding.** The filter is seeded from the first request, or after a joint-space gap, because the hook does not receive the present pose. A start inside the margin is then trusted as the starting point.
- **CM4 cost in the control loop is not measured.** The causal v2 filter alone costs 1.4–1.6 ms at the median, 6.1–6.8 ms at p99 and up to 10.6–13.6 ms per tick on a standalone bench beside an idle daemon (motors on), inside a 20 ms tick that also does motor I/O. The hook itself has never run in a daemon on the robot. The robot backend writes the motors before IK, so a slow tick delays the next write rather than corrupting it. The [deployment decision](decisions/0010-defer-daemon-integration.md) records the current blockers and what to validate before any robot trial.
- **Targets, not measured poses.** v1 checks the commanded pose. Measured overshoot (fear1, downcast1) needs the margin, or v2's prediction.
- **Version skew.** The patch is per version. The adapter imports the daemon's own `reachy_mini` kinematics data, so it follows the installed version.

## What to propose to Pollen (E3)

1. The hook as above: generic, off by default, about 85 lines, with no safeshell code in the daemon. Ask whether they prefer a Python entry-point group (`reachy_mini.pose_filters`) to a `module:factory` flag. Ask also for a config-file key, so the desktop app and the systemd unit can set it.
2. Two inputs to the filter: the present head pose and body yaw, for seeding, and the name of the playing move, for retract allowlists and logs. Both are already available in the backend.
3. A matching joint-space hook at the motor write (position (c)), or routing `set_head_joints` through FK, so no path bypasses the check.
4. Tests against their mockup backend (log, enforce, failing filter, restart). This prototype checked the same cases by hand.
