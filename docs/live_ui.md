# Live operator console

A local web page to play Reachy Mini moves with or without the collision filter, change the thresholds
between runs (and the measured abort threshold during a run), watch clearance live and label contact.
It is a supervised test tool on one unit, not a hardware interlock. **Play moves the robot.**

```
pip install -e ".[ui,moves]"            # gradio, aiohttp, scipy; the emotions/dances libraries
cd native && maturin develop --release   # optional: the native filter (else the Python filter is used)
HF_HUB_OFFLINE=1 python -m demo.live_ui --url http://<robot-ip>:8000
```

The page is served on `http://127.0.0.1:7860` only. Options: `--port`, `--python-filter`, `--say`,
`--advanced` (the full page below).
Keep the robot in view, no app running, and the independent stop ready in a terminal:
`python robot/stop_now.py --execute --url http://<robot-ip>:8000`.

## Default page: before / after

One move list (risky first, then typical), with **Original**, **Predictive clearance**, **Target clearance**,
and buttons to play the original then each filtered version. STOP (or Escape) cancels the run. The result
line reports minimum clearance measured during playback (pollen-coarse) and the share of ticks modified.

[**Predictive clearance**](filter_v2.md) is the default filter: it uses the tracking model to predict how
the head and Stewart rods will move, with a gentle approach for retract poses (logs `<move>_v2.jsonl`).
Its plan is checked with rim60 at its 3 mm target margin (retract poses: never below their own deepest
frame), at most 1.25× the original's speeds (or the filter's 25 mm/s, 30°/s release floor) and the library
cap, then every streamed segment with pollen-coarse at the plan's own minimum − 0.1 mm.
**Target clearance** checks the commanded poses with pollen-coarse at 8 mm, without a tracking model
(logs `<move>_on.jsonl`). Fixed settings: 1×, **measured abort off** (monitored and logged,
never aborts), no "accept contact" gate. The library speed cap, the filtered-vs-original speed
check (≤ 1.25×) and the planned-path checks of a filtered plan stay; STOP cancels and holds.

**The head always ends at neutral**: after Original, after Filtered, between the two, after STOP (once
the hold has settled, 0.5 s) and after any error. On this page every goto (entry, return) uses a
non-decreasing rule instead of the 8 mm margin: the checked path may not go below min(start, end
clearance) − 1 mm, so being near or against the shell never blocks it. A start in contact (< 0 mm) first
backs off along the contact normal (4 mm, or enough to reach about +2 mm, at most 10 mm); a back-off that
would not gain at least half its distance is skipped and the checked path is used as is. The return to
neutral takes about 1.5–2 s. Telemetry still never triggers an abort here (logged only); a telemetry
fault holds without moving.

Network: one persistent HTTP session, warmed by the connection-check GET; control timeouts raised to
300 ms on this page (a new connection to the robot took about 100 ms), cancel retried three times within
about 1.8 s, 1 s allowed for the telemetry connection before the first sample (no write before it), then
the 100 ms stale-telemetry watchdog as before. Timeouts name the request ("GET /api/daemon/status: no
reply within 300 ms") and every error says which phase it happened in.

To be quick:
* every listed move is filtered and checked once at startup, in the background, Predictive clearance first (Python,
  1–2 min for the 25 moves on the Mac), then Target clearance (native, about 9 s) and the originals; the page does not
  wait for it and shows its progress;
* no checker verdicts on this page (they stay on `--advanced`);
* one connection check (`GET /api/daemon/status`) instead of the pre-flight GETs: motor mode is watched
  on every telemetry sample and REST moves are checked during the goto; no app check, so stop apps first;
* checked entry goto with a 1 s floor (return 1.5 s) and peak bounds of 30 mm/s and 45°/s (3× the
  advanced page): about 1 s from a start within 16 mm / 24°;
* **Whole-move optimisation** and **Original → Whole-move optimisation** appear when `demo/s0/<move>.optimized.json` exists (offline
  whole-move optimisation, [trajectory_optimisation.md](trajectory_optimisation.md)); same 1× behaviour, the
  file checked with its own geometry and margin before play, logs `<move>_opt.jsonl`;
* "Original then filtered" uses one connection: original, checked return to neutral, 1 s pause,
  checked entry, filtered, checked return to neutral.

Button press to motion on the fake daemon (cached plans; the robot adds Wi-Fi round trips, now 1 GET
instead of about 10): first goto 0.75–1.1 s before, 0.60 s after (0.5 s is the telemetry-rate window
before any write); start of the move itself 4.8–5.3 s before, 2.0 s after. Each move still logs to
`logs/ui/<time>_<move>_<on|off>.jsonl` (settings with `page: simple`, plan, every measured state, ticks,
summary).

### Compare the shell shapes

`demo/shape_player.py` plays the original, SafeShell on its own shape (rim60) or on Pollen's fine meshes, or both one
after the other. It runs on the robot, sends the targets as an app does and has its own page (see its docstring).
`python -m demo.live_ui --compare` does the same from a computer, with this page's checks: it needs a network
without 100 ms gaps.

### Limit sweeps

A third group on the default page: slow test moves (`demo/sweeps.py`) requested **beyond** the head-shell
or rod-shell boundary and played through the filter, so that the filtered output rides along the limit
and the operator can check by eye how close the head and the rods get. Only **Sweep: Predictive clearance** and
**Sweep: Target clearance** (for comparison): the originals reach into the shell by design and are refused,
also by the S0 player (their files are flagged `known_hit`). Speed 1× (default) or 0.5×; the head returns
to idle at the end, as for the other moves.

| Sweep | Duration | What it pushes |
|---|---|---|
| `sweep_tilt_circle` | 25 s | head tilted 35° leaning round 360°, at z = 0 then z = −15 mm |
| `sweep_yaw_tilt` | 25 s | the same circle with head yaw +30° then −30° relative to the body (cheeks) |
| `sweep_lateral_y` | 23 s | y ±50 mm (rods 2 and 5 at the side lips), then the same with a 15° roll |
| `sweep_back_x` | 12.5 s | x −40 mm, then y ±30 mm (rods 3/4 at the back lip) |
| `sweep_low_z` | 16 s | z −40 mm, then a 10° tilt circle (rim region) |
| `sweep_body_yaw` | 12 s | body yaw ±60° at z −10 mm with the head at a fixed world yaw (relative yaw ±60°) |

Each is a chain of min-jerk segments (tilt circles: a constant rate between min-jerk ramps), at most
37 mm/s, 58°/s and 45°/s of body yaw. A tilt "leans" the top of the head toward a body-frame direction
(forward, forward-left, …); circles are labelled in eight 45° slices. All 24 plans (6 sweeps × v2/v1 ×
1×/0.5×) pass the usual plan checks; the v1 filtered-vs-original speed check allows the v1 filter's own
release floor (25 mm/s, 30°/s), since several sweeps never translate or never turn the body. All are
precomputed at startup with the other moves (v2 about 2 min for the six).

During playback the status line names the segment playing ("tilt circle z=0: lean back"). The log gets a
`segment` event at each change and, after the run, one `sweep_segment` event per segment with the closest
head (rim60 clearance and shell region: front, front-left, …, from the head witness point) and rod
(centre-line distance to the rim band, rod 1–6) on the planned targets, on the poses predicted by the
filter's tracking models, and on the measured states (measured Stewart joints for the rods). The result
shows a table per segment: head predicted / measured, rod predicted / measured. When slow, Predictive clearance lets
a rod centre-line come to about 0.3 mm of the rim band on predicted poses (its calibrated rule), so the
lateral and backward sweeps are the ones to watch for rods. `python -m demo.sweeps --write` regenerates
`demo/sweeps/<name>.requested.json` (schema reachy-collision-trajectory/1, source `sweep`).

## Advanced page (`--advanced`)

## What a run does

1. **Filter on Play.** The move (emotions library or dances, 50 Hz) is filtered tick by tick with the
   chosen geometry and margin, natively if `reachy_collision_native` imports, else in Python. The page
   shows the backend, the time taken and the ticks modified.
2. **Offline plan check** (the S0 player's `check_plan`): the library speed cap at the chosen speed, the
   body-yaw seam and the segment range checks on every frame.
   * Filter ON: every frame and segment must keep the margin minus 0.1 mm (the filter checks straight
     pose-space segments, the player the daemon's goto geometry, and the native filter uses parry, not
     coal). The filtered move may not be more than 1.25× faster than the original.
   * Filter OFF: planned clearance below the margin is allowed; that is the point of playing originals.
   * A move that starts inside the margin (`waiting`, `mini-deep-sleep`) may be entered and played if no
     planned path goes more than 0.5 mm deeper than its first frame.
3. **Announce** the run aloud with `say`, for example "dying, filtered, 8 millimetres, half speed, abort at 5".
4. **Pre-flight** (daemon 1.15.1 running, motors enabled, no app, no REST move), then the A7 chain from
   `safety/`: telemetry watchdog (stale > 100 ms, rate < 40 Hz, mode change, malformed state), tracking
   and wobble disabled, entry path checked from the measured pose, slow min-jerk entry, then 50 Hz
   checked targets (`demo.play_filtered.stream`).
5. **Measured-pose abort**: the monitor aborts when measured clearance falls below the abort threshold,
   unless "monitor only" is ticked. Both can be changed during a run; the change is logged.
6. **Abort** = cancel moves, hold the measured pose, then a checked retreat to neutral (planned-path
   threshold = margin) unless the stop came from the operator, a telemetry fault or an ambiguous write.

STOP (or Escape on the page) cancels and holds without retreat, during a run or when idle. Only one
operation runs at a time. Every abort logs the hold it sent (`hold`: pose, body yaw, clearance).

## Recovery from contact

An abort holds the measured pose read just after the cancel, so the head can already be deeper than the
sample that triggered the abort, and the real head then settles a little below its target. On
2026-12-17, dying1 filtered (pollen-coarse, 8 mm, 0.25×) aborted at 4.9 mm measured; the hold was stored
at 2.7 mm (1.2 mm on rim60) and the head settled to 0.2–0.7 mm against the back shell block (roll 32°,
body yaw −16°). The planned output never went below 8.0 mm: in the fast roll-up (4° to 29° in 0.45 s
even at 0.25×) the real head overshot roll by ~2° while the body yaw lagged its target by ~8°.

Both recovery buttons work from inside the margin and are never blocked by the abort threshold:

* **Return to neutral (checked, slow)**: the planned goto path may not go below min(margin, start −
  0.5 mm); the measured guard aborts below min(abort threshold, start − 1 mm), unless "monitor only".
* **Back off from contact (checked, slow)**: a goto of a few mm (default 4) along the contact normal of
  the selected geometry, same orientation and body yaw. Refused unless the end pose gains at least half
  the distance and has an IK solution; same path and measured guards as the return. After an abort whose
  hold reads below 0 mm or below the abort threshold the page offers it (`back_off_offered` in the log).
  Back off first, then return to neutral.

Telemetry is read with the abort disabled until the start clearance is known; motion starts only after.
Errors are shown with their underlying reason (TaskGroup/ExceptionGroup wrappers are unwrapped). Play
from a pose below the abort threshold is refused with that reason and a hint to back off.

## Known hits

Playing a move unfiltered that touched the shell on this unit (dying1, dance2, dance3, side_peekaboo,
fear1, lonely1, and any move labelled light/heavy contact unfiltered in `data/labels_live.jsonl`) needs
the "I accept a possible contact" box. fear1 needs it filtered too: its contact came from overshoot and
the filter barely moves it.

## Logs and labels

Every run writes `logs/ui/<time>_<move>_<on|off>.jsonl`: settings (all controls, URL, commit), plan
(backend, filter time, ticks modified, thresholds, minimum planned clearance), pre-flight, every
measured state with its clearance, every target sent, threshold changes, abort and recovery, summary.
After a run, "no contact / light contact / heavy contact" and an optional note are appended to the run
log and to `data/labels_live.jsonl`, the ground-truth set.

The move list shows the offline checker verdict on the original targets for the selected geometry
(checker default margin: 5 mm coarse, 3 mm rim60; retract poses allowed).

## Limits

* Clearance is the model's (pollen-coarse or rim60) on targets and on the daemon's measured pose. It does
  not see overshoot, lag or a different unit. Measured clearance is only as fresh as the daemon state.
* The abort threshold is not a guarantee: at speed, the head can travel several mm between the last
  safe sample and the hold. An abort threshold above the margin makes filtered runs abort routinely.
* The native filter's per-tick budget (`max_queries=256`) can hold a move where the Python filter would
  follow it (seen on `yeah_nod` with rim60): this costs fidelity, not clearance.
* A network stop needs a working network and daemon; keep the independent stop and a hand ready.

Tests: `python -m pytest tests/test_live_ui.py` (fake daemon from `tests/test_safety.py`).
