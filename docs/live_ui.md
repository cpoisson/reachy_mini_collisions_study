# Live operator console

A local web page to play Reachy Mini moves with or without the collision filter, change the thresholds
between runs (and the measured abort threshold during a run), watch clearance live and label contact.
It is a supervised test tool on one unit, not a hardware interlock. **Play moves the robot.**

```
pip install -e ".[ui,moves]"            # gradio, aiohttp, scipy; the emotions/dances libraries
cd native && maturin develop --release   # optional: the native filter (else the Python filter is used)
HF_HUB_OFFLINE=1 python -m demo.live_ui --url http://<robot-ip>:8000
```

The page is served on `http://127.0.0.1:7860` only. Options: `--port`, `--python-filter`, `--no-say`.
Keep the robot in view, no app running, and the independent stop ready in a terminal:
`python stop_now.py --execute --url http://<robot-ip>:8000`.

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

STOP (or Escape on the page) cancels and holds without retreat, during a run or when idle. "Return to
neutral (checked, slow)" makes a slow goto to neutral whose path may not go deeper than the measured
start pose (0.5 mm tolerance) or below the margin; it honours the abort threshold and "monitor only", so
after a contact abort tick "monitor only" to bring the head back. Only one operation runs at a time.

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
