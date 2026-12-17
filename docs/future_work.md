# Future work: two-rate architecture (safety tier + interpolation tier)

Not benchmarked in this study. Recorded here for later exploration.

## Idea

Decouple the rates into two tiers:

- **Motion/safety tier** (slower, e.g. 50 Hz or lower): composes the final head pose (moves + tracking + wobble), validates it against the head/shell envelope (projection if needed), runs IK, and publishes a stream of *validated* poses or joint targets.
- **Low-level tier** (faster, e.g. 100 Hz): only interpolates between already-validated targets and writes them to the motors. It could live in the daemon or in the Rust motor controller.

This gives the safety check a larger time budget per validated pose, while the motors still receive a smooth, high-rate command.

## Facts from this study

- The daemon control loop was measured at about **48.8 Hz**, with a maximum interval of **26.6 ms**.
- The conversation app's `MovementManager` pushes `set_target` at **100 Hz**. Today the app oversamples the daemon, so about half of its targets are never used.
- Cost of the accurate check measured here: GJK between the full head hull and the 7 shell pieces takes ~16 µs on the Mac (~180 µs estimated on the CM4). Even the 50 Hz tier has ample budget. The two-rate split matters more for smoothness and for heavier checks (segment checks, projection) than for the basic test.

## Points to explore

a. **Interpolation between two safe poses is not guaranteed safe.** The free space around the shell rim is not convex, so a straight segment between two validated poses can clip the rim. The slow tier must either check the swept segment (subsampled checks, or a conservative swept-volume test) or bound the maximum displacement per slow step, so that the margin covers any deviation along the step. This ties directly into the Phase-2 speed/dynamic envelope.

b. **Consistent interpolation space.** The fast tier must interpolate in the same space the slow tier validated:
- interpolating joints when the check was done on poses (or the reverse) gives intermediate poses that were never checked;
- Stewart-platform joint interpolation does not map to straight pose segments.

c. **Added latency.** Validation at the slow rate plus interpolation adds up to one slow period of delay (~20 ms at 50 Hz, more at lower rates). This matters for face tracking, which already has stale-frame overshoot issues upstream, and for speech-synchronised wobble.

d. **Where the fast tier lives.**
- In the daemon `_update` loop (Python, ~49 Hz today): easy to change, but it would have to run faster and more regularly (the max interval is 26.6 ms).
- In the Rust motor controller: deterministic timing and no Python jitter, but the interpolation and its safety invariants move into firmware-adjacent code, so they need their own tests.
- In both cases, the slow tier must hand over its targets with timestamps, so that the fast tier interpolates and does not extrapolate.
