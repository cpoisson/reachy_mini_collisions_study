# S0: supervised filtered playback

S0 is a smoke test on one unit, not calibration or a hardware interlock. Never
replay a known hit unfiltered. Keep competing clients closed and the robot in
view. The normal player never sets the motor mode. Dry runs use only GETs;
tracking/wobble cannot be verified read-only in daemon 1.15.1.

1. With the robot stationary and supported as appropriate, verify no app or
   other controller owns it, tracking and wobble are off, the daemon is running
   1.15.1, and its motors are enabled. Verify offsets are off before arming:
   clearing live offsets can itself change the effective target. Review the
   filtered output offline. Run from the repository root:
   `python -m demo.play_filtered demo/s0/lonely1.filtered.json --speed 0.25`.
2. In a second terminal prepare `python -m robot.stop_now --execute`. Its default
   `--mode hold` cancels moves, reads the measured pose and requests an
   acknowledged hold without changing motor mode. Use only if a stop is
   needed. `--mode disabled` is an explicit escalation: **the head drops onto the shell: put a hand under it first**.
   `--mode gravity_compensation` is only for compatible backends (1.15.1
   AnalyticalKinematics refuses it); it also releases yaw/antenna torque.
   There is no automatic mode fallback or torque restoration. Without
   `--execute` the independent script is a dry run. Use the same `--url`
   in both commands when selecting a different daemon.
3. Run the player again with `--execute --log s0-fear1-quarter.jsonl`. It checks
   the whole trajectory and the entry path, disables tracking/wobble, then
   waits for a fresh, stable measured pose, checks the path to frame 0 again,
   and enters via a slow minjerk goto.
   Press **q** (no Enter) or Ctrl-C to cancel and hold without retreat. If
   control is uncertain, use the independent stop; it works without the player
   but still needs a working network/daemon. Have a physical intervention plan.
4. Review the trace and the robot after each run. Only if the operator judges
   the last run safe, repeat at `--speed 0.5`, then `--speed 1.0`, each with a
   new log. Do not separately increase amplitude in the same step. An abort is
   not permission to retry; inspect the fault and the actual pose first.

## Trajectory JSON v1

Filename: `demo/s0/<move>.<kind>.json`. A file is one object:

```json
{
  "schema": "reachy-collision-trajectory/1",
  "move": "dance2",
  "source": "emotions",
  "kind": "filtered",
  "known_hit": true,
  "filter": {"margin_mm": 8.0, "geometry": "pollen-coarse", "geometry_hash": "<hash>", "git": "<commit>"},
  "rate_hz": 50,
  "frames": [
    {"t": 0.0, "head": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]], "body_yaw": 0.0,
     "antennas": [0.0,0.0], "clearance_mm": 12.3, "modified": true}
  ]
}
```

- `source`: `emotions`, `dances`, or `recorded_run`. `move` uses letters,
  digits, underscores or hyphens, beginning with a letter/digit. `kind`:
  `requested` or `filtered`. `known_hit` is a boolean for observed unfiltered
  contact on this unit. Even if metadata claims otherwise, the known contact
  names in the study are blocked in requested/unfiltered files. Both versions
  of `fear1` are excluded from S0.
- `filter`: `null` for requested files; otherwise all four provenance fields
  are required and `margin_mm` must meet the planned-path threshold (8 mm by
  default). The player independently checks every frame and segment with
  `reachy_collision.Envelope("pollen-coarse").distance_mm`; provenance strings are labels,
  not authenticated geometry or commit checks.
- Each `t` is seconds from zero, strictly increasing and within 10 µs of
  `index / rate_hz` (positive, at most 1000 Hz). `head` is the world-frame SDK
  rigid transform (translation in metres; last row checked to 1e-6). For
  six-decimal exports, rotation orthogonality and determinant are checked to
  3e-6 before projecting onto SO(3) for both checking and playback.
  `body_yaw` and antennas are radians, antennas in SDK
  wire order `[right,left]`. Missing or `null` antennas keep the current
  target during streaming. `clearance_mm` (number) and `modified` (boolean) are
  optional except for filtered known hits: every frame must report clearance
  at least the planned-path threshold, and at least one must mark `modified:
  true`. These annotations do not substitute for recomputed clearance.
  Non-finite values, duplicate keys, unknown fields and mismatched filenames
  are rejected.

## Safety and trace semantics

`/api/state/ws/full` requests 60 Hz to allow overhead; if the route is explicitly
absent the monitor times out each `/api/state/full` GET at 50 ms. Execution
requires at least 50 Hz measured receipt rate and aborts on loss of valid
telemetry for 100 ms, malformed state, model exceptions, motor mode changes or
measured clearance below `--abort-threshold-mm` (default **5 mm**). The
independent `--plan-threshold-mm` (default **8 mm**, 5 + 3) applies to all
planned paths, including entry and retreat. Both values are logged. Plug in
`Monitor(..., clearance, ...)` with a `clearance(world_pose_4x4, body_yaw_rad)`
callable returning signed millimetres.

Every recovery starts with UUID-based REST cancellation and a backend-wide
SDK `stop_move` (no wire acknowledgment), retried up to three times within
roughly 0.5 s. A fresh measurement supplies the hold target. If REST moves
remain, do not send a hold; if the SDK stop failed but the REST list is clear,
attempt the hold and report the cancellation failure. An ambiguous command
result requires a measured hold, not a retreat. Operator stops, monitor
faults and rejected retreat paths also suppress retreat. In installed 1.15.1,
REST goto defaults to minjerk and uses linear XYZ/body yaw and signed scalar
head yaw with residual pitch/roll SLERP, not a full-rotation SLERP. Entry and
retreat sample that same geometry (at most 1 mm/1° per subinterval).

The player schedules acknowledged REST `set_target` writes at the nominal
50 Hz hardware rate, skips overdue ticks instead of bursting, and checks
both the segment and the one-tick speed of the target actually sent.
Two speed gates apply to every frame of the time-scaled plan:

- **Relative gate (filtered files).** A filtered file's per-frame speed must not exceed 1.25× the
  maximum per-frame speed of its sibling `.requested.json`, read raw even when that move is a refused
  known hit. A filtered file without a sibling is refused. The filter must not speed the head up.
- **Absolute anomaly guard (all files).** The 1× cap is the cleaned library maximum × 1.1, times the
  chosen playback factor. Every library move passes at 1×, so a step above it is a discontinuity, not
  motion the library contains. (The earlier pooled p99.9 caps refused legitimate library motion.)

| Target speed at 1× | p99.9 (reference only) | Plain max after cleaning | Cap (max × 1.1) |
|---|---:|---:|---:|
| XYZ translation (m/s) | 0.403931 | 1.578940 | 1.736834 |
| Head rotation (rad/s) | 17.293838 | 34.906585 | 38.397244 |
| Body yaw (rad/s) | 5.547247 | 15.876700 | 17.464370 |

Drop frame 0 of each clip before differencing consecutive world-space targets
from `motions.load()` at 50 Hz. Divide XYZ distance, principal SO(3) angle and
absolute yaw difference wrapped to [−π, π] by 0.02 s. Use a pooled linear
percentile over 36,564 remaining pairs (87 emotions, snapshot
`1e0cb80386adcd85b79bebe2e1c4fa7959a1a3f6`; 20 dances, library 0.2.1).
The plain maxima remain high even after cleaning; neither statistic is a
calibrated safety limit. No frame is exempt from the player's speed gate, and
body-yaw wrap seam steps are rejected because the SDK interpolates yaw as a scalar.

The JSONL records monotonic send/ack/state
receipt times, skipped ticks, requested targets and effective target joints
observed in daemon state. An `ok` reply means **stored**, not that IK succeeded
or actuators applied that tick. Daemon IK joint snapshots are asynchronous,
not per-command acknowledgments. Likewise the daemon timestamp describes
state assembly, not sensor freshness; cached hardware readings may go stale
without a stream interruption. A blocking clearance callable can delay the
in-process watchdog and key handling; keep the independent stop ready. No
network stop can guarantee a stop on loss of connectivity. Sampled model checks are not a proof of continuous clearance,
actuator tracking, absence of overshoot, or protection on a different unit.
Daemon IK may also adjust yaw. The older acquisition/replay scripts do not
use this safety chain; use the S0 player for this procedure.

Loopback validation: `python -m unittest discover -s tests -v`. The rate test
prints achieved targets/second, telemetry receipts/second, and skipped ticks.
