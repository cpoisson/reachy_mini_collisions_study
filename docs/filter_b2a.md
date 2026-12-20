# Reference filter (B2a)

`reachy_collision.filter.SafetyFilter` is the Python reference for the per-tick head/shell filter described in `docs/plan.md`. It runs on the coarse geometry (`pollen-coarse`) with a constant margin. It is meant to fix the semantics and measure motion impact, not to run in the daemon as is: a native port comes later (A3, A3b).

## What it does on each tick

The input is what the daemon has just before IK: a world head pose and the body yaw passed to `set_target`.

1. **Effective request.** The filter first computes what the robot would do without it. If the IK joints are outside the joint limits, the motors saturate them, so the request becomes the forward kinematics of the clamped joints. If the IK has no solution, the daemon keeps its previous joints, so the previous request is reused. Both cases are counted separately. The effective request is the reference for every deviation number below.
2. **Body yaw and slack.** The body yaw is resolved with the daemon's own IK call (`AnalyticalKinematics` with automatic body yaw, from the installed `reachy_mini`). There is no approximation here. The safety slack is `s = clearance − margin`. The margin is a constant; `FilterConfig.margin_map` is the hook for a margin that depends on the pose and the shell piece.
3. **Candidates.** The filter tries candidates in order and keeps the first that passes the gate:
   - the request itself, or, right after a correction, the request plus the previous deviation shrunk by the release rate (25 mm/s and 30°/s), so the output rejoins the request without a jump;
   - if the request is unsafe: its projection (gradient steps on the clearance using the GJK/EPA normal and witness point, with every shell piece within 2 mm of the minimum, aiming 1 mm past the margin), then bisection from the last output toward that projection;
   - if the request is safe: bisection from the last output toward it;
   - a slide: a rate-limited step toward the request, projected back out, for when a shell piece blocks the straight path;
   - an escape: the last output translated straight out (along the best of the active normals, their sum, or straight up) at the release rate;
   - hold: the last validated output.

   Every candidate is speed-limited from the last output, then its body yaw is resolved again by the IK before the gate. **The output never moves faster than the request at the same tick**, plus a small release floor. Per tick, its translation, rotation and body-yaw steps are each at most max(the request's step at this tick, the release floor). The floor is 25 mm/s and 30°/s (configurable) and shrinks linearly to a fifth as the slack drops from 5 mm to 0. Inside the margin only the floor applies. Absolute caps (500 mm/s, 750°/s, body yaw 600°/s) bound everything. Correcting, holding, releasing or escaping therefore never speeds the head up next to the shell. The release floor is also a first, gentle form of the approach speed limit of G6.
4. **One acceptance gate.** Finite IK joints within the joint limits, a finite forward-kinematics round trip, `s ≥ floor`, and a segment check from the last output. `floor` is 0 from a safe state. From inside the margin it is the current slack, so the slack can only increase, and the exit is gradual: only the release floor applies there.
5. **Segment check.** Clearance changes by at most the displacement of the head point that moves most. A segment of displacement `D` (translation plus head radius × rotation) between slacks `s_a` and `s_b` is therefore safe when `(s_a + s_b − D) / 2 ≥ floor`. Otherwise it is subdivided (at most 64 samples, finer near the boundary) and the same bound is applied to each piece. The segment is the straight line in pose space. The motors follow a joint-space path. Over one tick of the 13 recorded runs (about 25 Hz), the two midpoints differ by at most 2.3 mm and 2.4°, and the clearance by at most 0.54 mm. The margin has to absorb that.

**Enforce mode** is fail-safe. An exception or a deadline overrun returns the last validated output and counts a failure. Three failures in a row latch the filter, which then holds until `unlatch()` is called with a fresh seed. **Log mode** passes the request through unchanged, logs what enforce mode would have done, and fails open. The tests cover both.

**Known-safe poses.** `FilterConfig.allowlist` takes a function of the tick context (pose, body yaw, caller tag, contact, slack). `move_allowlist()` trusts requests tagged with one of Pollen's retract moves (`mini-deep-sleep`, `sleep`, `waiting`, `toc-toc-toc`). Allowed ticks skip the slack and segment conditions but keep the kinematic checks and the rate limits. Nothing is allowlisted by default.

## Results

Run with `HF_HUB_OFFLINE=1 python experiments/04_filter_v1/filter_b2a.py --margin 5` and `--margin 8` (and `--geometry rim60 --margin 3`). The full tables are in `experiments/04_filter_v1/results/filter_b2a_m5.txt` and `experiments/04_filter_v1/results/filter_b2a_m8.txt` (JSON next to them). The 13 recorded runs use the commanded targets with the reconstructed body yaw, at the recorded rate (about 25 Hz). The library uses the dataset targets at 50 Hz: 107 moves and 36,778 ticks.

**Protection.** On the 13 runs and the whole library, every move that starts outside the margin keeps every output and every sampled segment at or above the margin (minimum output slack 0.005 mm at both margins). Five moves start inside it: `mini-deep-sleep`, `toc-toc-toc`, `waiting` and `wake-mini-up` start at about −4.5 mm, and `grid_snap` starts at 5.9 mm, which is inside the 8 mm margin. For those, the slack never decreases and the head leaves at the release rate. This is the coarse geometry's verdict, not a guarantee on the robot. fear1 is the weak spot. Its commanded targets keep 7.9 mm, so at 5 mm the filter leaves it untouched, and at 8 mm it moves it by at most 0.6 mm on the run (1.2 mm on the dataset version). On the robot, fear1 overshot its target and touched. A margin on targets does not cover that overshoot.

**Speed.** On every tick of the 13 runs and the 107 library moves, at 5 and 8 mm and with rim60 at 3 mm, the output step stays within max(request step, release floor). The worst excess is 0.003° of rounding. On the S0 files, the filtered move's maximum frame speed is at most 1.00× the requested move's, for both translation and rotation. Before this change it was up to 4.4× (side_peekaboo).

**Motion impact** (ticks modified includes speed limiting and release):

| set | margin | ticks modified | deviation p99 | deviation max |
|---|---:|---:|---|---|
| confirmed no-hit moves except `waiting` (library) | 5 mm | 7.5 % | 3.8 mm / 7.6° | 6.5 mm / 11.4° |
| same | 8 mm | 8.6 % | 3.8 mm / 7.6° | 6.6 mm / 11.6° |
| library outside the 6 observed hits | 5 mm | 24.2 % | 16.5 mm / 20.8° | 27.9 mm / 66.2° |
| same | 8 mm | 27.6 % | 22.7 mm / 25.0° | 28.1 mm / 66.1° |
| recorded hit runs (targets) | 8 mm | 29.0 % | 36.7 mm / 32.0° | 38.0 mm / 33.4° |

The speed rule costs motion fidelity:

- **Catching up is slow.** Once the output lags, it can only catch up when the request moves slower than the release floor. Over half of the modified library ticks have a safe request: the output is still on its way back.
- **No-hit moves are touched only where the request is broken.** These are frames where the IK has no solution or the joints saturate. There, the unfiltered robot itself jumps (the daemon keeps its last joints, then snaps to the next solvable target). The filter now follows such jumps at the request's own speed instead of copying them. curious1, welcoming2 and proud3 are touched only because of such frames; amazed1, downcast1 and relief1 are untouched.
- **Moves that never come near the margin** account for 5.1 % of library ticks modified at 5 mm. This comes from the same broken frames and from the absolute caps on jumps (`grid_snap`, `neck_recoil`).

The library numbers are dominated by moves that rest low in the shell, which the coarse meshes read as penetrating: `mini-deep-sleep`, `toc-toc-toc`, `waiting`, `wake-mini-up`, `switch-personality`, `write-tag`, plus `side_peekaboo` and `jackson_square`.

**Pollen's retract poses.** The coarse geometry flags all of them: `mini-deep-sleep`, `waiting` and `toc-toc-toc` request −4.5 to −4.6 mm on every tick, and the SDK sleep pose −5.9 mm. Without the allowlist, the filter keeps the head up to 14–18 mm (5 mm margin) or 19–25 mm (8 mm margin) away from where Pollen put it. With `move_allowlist()` they pass unchanged. Moves that start at the sleep pose (`wake-mini-up`) or pass through it need the same treatment; they are not in the default allowlist.

**Cost per tick** (Mac M2 Pro, Python, everything included; µs):

| class | margin 5 p50 / p99 / max | margin 8 p50 / p99 / max | rim60 at 3 mm p50 / p99 / max |
|---|---|---|---|
| ordinary | 136 / 398 / 12,181 | 137 / 1,086 / 12,066 | 282 / 1,524 / 21,275 |
| releasing | 206 / 2,983 / 20,079 | 212 / 2,908 / 4,872 | 498 / 9,194 / 77,167 |
| projecting | 363 / 2,033 / 23,398 | 355 / 2,556 / 18,569 | 1,451 / 11,562 / 63,667 |
| penetrating (request penetrates the meshes) | 1,337 / 4,401 / 23,374 | 1,236 / 4,986 / 19,702 | 4,984 / 29,900 / 151,504 |
| fallback (hold) | 2,116 / 2,597 / 3,108 | 2,291 / 2,649 / 2,793 | 10,101 / 12,718 / 26,652 |

Most of the tail comes from fine segment sampling when the output sits on the boundary, times the number of candidates tried. The median ordinary tick (about 140 µs) is one IK call, one FK round trip and one or two clearance queries. This Python prototype is far from the 1 ms worst-class budget on the CM4. The native port should keep the same gate and limit the candidates and samples per tick.

## Refined geometry (rim60) at 3 mm

`Envelope("rim60")` loads the 60 rim pieces of `assets/meshes/shell_rim_60` and the exact hull of Pollen's visual head parts (2,233 vertices), as described in `experiments/02_convex_geometry/README.md`. It is not the default yet. With the same filter at 3 mm (`experiments/04_filter_v1/results/filter_b2a_rim60_m3.txt`):

- **Retract poses.** They now read −0.8 to −1.8 mm instead of −4.5 to −5.9 mm. Without the allowlist they are still held, but only up to 6–12 mm away.
- **Library outside the hits.** 22.7 % of ticks are modified, with p99 deviation 11.9 mm / 16.7°. At 5 mm with the coarse meshes it was 24.2 %, with 16.5 mm / 20.8°.
- **No output goes below the margin.** The minimum output slack is 0.06 mm.
- **fear1 is still untouched on targets.** Its targets keep 6.8 mm on rim60, so a 3 mm margin on targets cannot catch it. Its 3 mm catch in `experiments/02_convex_geometry/README.md` is on measured poses.
- **Cost.** It is about twice the coarse model on ordinary ticks (282 µs median in Python) and up to 150 ms on the worst penetrating tick. It needs the native port.

## Limits

- Coarse geometry only. Its known errors (about 5 mm conservative at rest, at least 3.5 mm optimistic in head-up plus roll) go straight into the filter. The refined rim profile (A1b) plugs in through `Envelope(geometry=...)`.
- The deviation reference is the effective request. Moves with unreachable frames (for example `understanding1`, where the IK has no solution on any frame) or saturated joints are reported but not counted as filter changes.
- The release floor, its scaling near the shell and the absolute caps are prototype values, not measured motor capabilities (that is S2).
- Targets only: no face tracking, no wobble, and no measured-versus-target overshoot.
