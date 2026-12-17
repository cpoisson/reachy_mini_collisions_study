# Reference filter (B2a)

`reachy_collision.filter.SafetyFilter` is the Python reference for the per-tick head/shell filter described in `docs/plan.md`. It runs on the coarse geometry (`pollen-coarse`) with a constant margin. It is meant to fix the semantics and measure motion impact, not to run in the daemon as is: a native port comes later (A3, A3b).

## What it does on each tick

The input is what the daemon has just before IK: a world head pose and the body yaw passed to `set_target`.

1. **Effective request.** The filter first computes what the robot would do without it. If the IK joints are outside the joint limits, the motors saturate them, so the request becomes the forward kinematics of the clamped joints. If the IK has no solution, the daemon keeps its previous joints, so the previous request is reused. Both cases are counted separately. The effective request is the reference for every deviation number below.
2. **Body yaw and slack.** The body yaw is resolved with the daemon's own IK call (`AnalyticalKinematics` with automatic body yaw, from the installed `reachy_mini`). There is no approximation here. The safety slack is `s = clearance − margin`. The margin is a constant; `FilterConfig.margin_map` is the hook for a margin that depends on the pose and the shell piece.
3. **Candidates.** The filter tries candidates in order and keeps the first that passes the gate:
   - the request itself, or, right after a correction, the request plus the previous deviation shrunk by the release rate (50 mm/s and 50°/s), so the output rejoins the request without a jump;
   - if the request is unsafe: its projection (gradient steps on the clearance using the GJK/EPA normal and witness point, with every shell piece within 2 mm of the minimum, aiming 1 mm past the margin), then bisection from the last output toward that projection;
   - if the request is safe: bisection from the last output toward it;
   - a slide: a rate-limited step toward the request, projected back out, for when a shell piece blocks the straight path;
   - an escape: the last output translated straight out (along the best of the active normals, their sum, or straight up) at the release rate;
   - hold: the last validated output.

   Every candidate is rate-limited from the last output (500 mm/s, 750°/s, body yaw 600°/s), and its body yaw is resolved again by the IK before the gate.
4. **One acceptance gate.** Finite IK joints within the joint limits, a finite forward-kinematics round trip, `s ≥ floor`, and a segment check from the last output. `floor` is 0 from a safe state. From inside the margin it is the current slack, so the slack can only increase and the exit is gradual: the rate limits drop to the release rates there.
5. **Segment check.** Clearance changes by at most the displacement of the head point that moves most. A segment of displacement `D` (translation plus head radius × rotation) between slacks `s_a` and `s_b` is therefore safe when `(s_a + s_b − D) / 2 ≥ floor`. Otherwise it is subdivided (at most 64 samples, finer near the boundary) and the same bound is applied to each piece. The segment is the straight line in pose space. The motors follow a joint-space path. Over one tick of the 13 recorded runs (about 25 Hz), the two midpoints differ by at most 2.3 mm and 2.4°, and the clearance by at most 0.54 mm. The margin has to absorb that.

**Enforce mode** is fail-safe. An exception or a deadline overrun returns the last validated output and counts a failure. Three failures in a row latch the filter, which then holds until `unlatch()` is called with a fresh seed. **Log mode** passes the request through unchanged, logs what enforce mode would have done, and fails open. The tests cover both.

**Known-safe poses.** `FilterConfig.allowlist` takes a function of the tick context (pose, body yaw, caller tag, contact, slack). `move_allowlist()` trusts requests tagged with one of Pollen's retract moves (`mini-deep-sleep`, `sleep`, `waiting`, `toc-toc-toc`). Allowed ticks skip the slack and segment conditions but keep the kinematic checks and the rate limits. Nothing is allowlisted by default.

## Results

Run with `HF_HUB_OFFLINE=1 python filter_b2a.py --margin 5` and `--margin 8`. The full tables are in `results/filter_b2a_m5.txt` and `results/filter_b2a_m8.txt` (JSON next to them). The 13 recorded runs use the commanded targets with the reconstructed body yaw, at the recorded rate (about 25 Hz). The library uses the dataset targets at 50 Hz: 107 moves and 36,778 ticks.

**Protection.** On the 13 runs and the whole library, every move that starts outside the margin keeps every output and every sampled segment at or above the margin (minimum output slack 0.005 mm at both margins). Five moves start inside it: `mini-deep-sleep`, `toc-toc-toc`, `waiting` and `wake-mini-up` start at about −4.5 mm, and `grid_snap` starts at 5.9 mm, which is inside the 8 mm margin. For those, the slack never decreases and the head leaves at the release rate. This is the coarse geometry's verdict, not a guarantee on the robot. fear1 is the weak spot. Its commanded targets keep 7.9 mm, so at 5 mm the filter leaves it untouched, and at 8 mm it moves it by at most 0.6 mm on the run (1.2 mm on the dataset version). On the robot, fear1 overshot its target and touched. A margin on targets does not cover that overshoot.

**Motion impact** (ticks modified includes rate limiting and release):

| set | margin | ticks modified | deviation p99 | deviation max |
|---|---:|---:|---|---|
| confirmed no-hit moves except `waiting` (library) | 5 mm | 0.00 % | 0 | 0 |
| same | 8 mm | 0.41 % | 0 | 0.9 mm / 0.4° |
| library outside the 6 observed hits | 5 mm | 12.9 % | 16.2 mm / 13.4° | 21.6 mm / 31.4° |
| same | 8 mm | 16.7 % | 24.7 mm / 12.1° | 29.0 mm / 25.1° |
| recorded hit runs (targets) | 8 mm | 17.6 % | 37.1 mm / 33.1° | 39.4 mm / 34.9° |

The library numbers are dominated by moves that rest low in the shell, which the coarse meshes read as penetrating: `mini-deep-sleep`, `toc-toc-toc`, `waiting`, `wake-mini-up`, `switch-personality`, `write-tag`, plus `side_peekaboo` and `jackson_square`. 39 of 107 moves are touched at 5 mm and 47 at 8 mm.

**Pollen's retract poses.** The coarse geometry flags all of them: `mini-deep-sleep`, `waiting` and `toc-toc-toc` request −4.5 to −4.6 mm on every tick, and the SDK sleep pose −5.9 mm. Without the allowlist, the filter keeps the head 14–17 mm (5 mm margin) or 23–26 mm (8 mm margin) away from where Pollen put it, on every tick. With `move_allowlist()` they pass unchanged. Moves that start at the sleep pose (`wake-mini-up`) or pass through it need the same treatment; they are not in the default allowlist.

**Cost per tick** (Mac M2 Pro, Python, everything included; µs):

| class | margin 5 p50 / p99 / max | margin 8 p50 / p99 / max |
|---|---|---|
| ordinary | 109 / 1,236 / 18,678 | 109 / 2,903 / 34,647 |
| releasing | 173 / 4,036 / 30,576 | 168 / 11,920 / 46,519 |
| projecting | 521 / 14,373 / 33,362 | 640 / 13,129 / 33,133 |
| penetrating (request penetrates the meshes) | 1,133 / 14,601 / 48,376 | 1,787 / 17,904 / 38,977 |
| fallback (hold) | 2,104 / 11,813 / 37,528 | 2,063 / 2,715 / 4,152 |

Most of the tail comes from fine segment sampling when the output sits on the boundary, times the number of candidates tried. The median ordinary tick (about 110 µs) is one IK call, one FK round trip and one or two clearance queries. This Python prototype is far from the 1 ms worst-class budget on the CM4. The native port should keep the same gate and limit the candidates and samples per tick.

## Limits

- Coarse geometry only. Its known errors (about 5 mm conservative at rest, at least 3.5 mm optimistic in head-up plus roll) go straight into the filter. The refined rim profile (A1b) plugs in through `Envelope(geometry=...)`.
- The deviation reference is the effective request. Moves with unreachable frames (for example `understanding1`, where the IK has no solution on any frame) or saturated joints are reported but not counted as filter changes.
- Rate limits and release rates are prototype values, not measured motor capabilities (that is S2).
- Targets only: no face tracking, no wobble, and no measured-versus-target overshoot.
