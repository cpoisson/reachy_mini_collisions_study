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
   `python -m demo.play_filtered demo/s0/fear1.filtered.json --speed 0.25`.
2. In a second terminal prepare `python stop_now.py --mode disabled --execute`
   but do not run it unless a stop is needed. **Disabled cuts torque: be ready
   to support the head before using it.** `--mode gravity_compensation` is an
   alternative only on a compatible backend (1.15.1 AnalyticalKinematics
   refuses it); it also releases yaw/antenna torque. There is no automatic mode
   fallback or torque restoration. The independent script defaults to dry-run
   without `--execute`. Both commands accept `--url` to select the same daemon.
3. Run the player again with `--execute --log s0-fear1-quarter.jsonl`. It checks
   the whole trajectory and the entry path, disables tracking/wobble, then
   checks the measured-to-frame-0 path again and enters via a slow minjerk goto.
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
  "move": "fear1",
  "source": "emotions",
  "kind": "filtered",
  "known_hit": true,
  "filter": {"margin_mm": 8.0, "geometry": "pollen-coarse", "geometry_hash": "<hash>", "git": "<commit>"},
  "rate_hz": 50,
  "frames": [
    {"t": 0.0, "head": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]], "body_yaw": 0.0,
     "antennas": [0.0,0.0], "clearance_mm": 12.3, "modified": false}
  ]
}
```

- `source`: `emotions`, `dances`, or `recorded_run`. `move` uses letters,
  digits, underscores or hyphens, beginning with a letter/digit. `kind`:
  `requested` or `filtered`. `known_hit` is a boolean for observed unfiltered
  contact on this unit. Even if metadata claims otherwise, the known contact
  names in the study are blocked in requested/unfiltered files.
- `filter`: `null` for requested files; otherwise all four provenance fields
  are required and `margin_mm` must be at least 8. The player independently
  checks the path with the default coarse mesh; provenance strings are labels,
  not authenticated geometry or commit checks.
- Each `t` is seconds from zero, strictly increasing and within 10 µs of
  `index / rate_hz` (positive, at most 1000 Hz). `head` is the world-frame SDK
  rigid transform (translation in metres; rotation matrix and homogeneous last
  row checked to 1e-6). `body_yaw` and antennas are radians, antennas in SDK
  wire order `[right,left]`. Missing or `null` antennas keep the current
  target during streaming. `clearance_mm` (number) and `modified` (boolean) are
  optional annotations; neither overrides the live checks. Non-finite values,
  duplicate keys, unknown fields and mismatched filenames are rejected.

## Safety and trace semantics

`/api/state/ws/full` requests 60 Hz to allow overhead; if the route is explicitly
absent the monitor times out each `/api/state/full` GET at 50 ms. Execution
requires at least 50 Hz measured receipt rate and aborts on loss of valid
telemetry for 100 ms, malformed state, model exceptions, motor mode changes or
measured clearance below 8 mm. Plug in `Monitor(..., clearance, ...)` with a
`clearance(world_pose_4x4, body_yaw_rad)` callable returning signed millimetres.

Every automatic recovery starts with UUID-based REST cancellation and a
backend-wide SDK stop (the SDK provides no acknowledgment). A new confirmed
measurement supplies the hold target. Recovery stays at hold if the operator
stopped it, live supervision failed, or the sampled neutral path is rejected;
it never guesses a pose after an ambiguous command result. The SDK goto starts
from its own measured pose and interpolates linear XYZ/body yaw and scalar
head yaw with residual pitch/roll SLERP. Entry and retreat use that same
geometry for sampling (at most 1 mm/1° per subinterval).

The player schedules acknowledged REST `set_target` writes at the nominal
50 Hz hardware rate, skips overdue ticks instead of bursting, and checks the
segment actually sent after a skip. The JSONL records monotonic send/ack/state
receipt times, skipped ticks, requested targets and effective target joints
observed in daemon state. An `ok` reply means **stored**, not that IK succeeded
or actuators applied that tick. Daemon IK joint snapshots are asynchronous,
not per-command acknowledgments. Likewise the daemon timestamp describes
state assembly, not sensor freshness; cached hardware readings may go stale
without a stream interruption. No network stop can guarantee a stop on loss of
connectivity. Sampled model checks are not a proof of continuous clearance,
actuator tracking, absence of overshoot, or protection on a different unit.
Daemon IK may also adjust yaw. The older acquisition/replay scripts do not
use this safety chain; use the S0 player for this procedure.

Loopback validation: `python -m unittest discover -s tests -v`. The rate test
prints achieved targets/second, telemetry receipts/second, and skipped ticks.
