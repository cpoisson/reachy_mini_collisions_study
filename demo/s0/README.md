# S0 demo trajectories

Prefiltered trajectories for the early robot demo (ticket S0). Each move has two files:

- `<move>.filtered.json`: the output of the reference filter (`docs/filter_b2a.md`) with the coarse geometry and a conservative 8 mm margin. This is the only version to play on the robot.
- `<move>.requested.json`: the dataset targets the filter received, resampled at 50 Hz. It is for side-by-side comparison in the viewer. Never play it for a move with `"known_hit": true`.

- `<move>.optimized.json` (dying1, headbanger_combo): an offline whole-move optimisation against the predicted measured pose (`docs/trajectory_optimisation.md`), kind `filtered`, `filter.method` naming the optimiser, `clearance_mm` on rim60 (its `filter.geometry`), margin 3 mm. Played from the live UI's Whole-move optimisation buttons.

Format (`"schema": "reachy-collision-trajectory/1"`): `frames` at 50 Hz, each with `t` [s], `head` (4×4 world head pose in metres, as passed to `set_target(head=...)`), `body_yaw` [rad, the value to pass to `set_target`], `antennas` [rad], `clearance_mm` (coarse-mesh clearance at the body yaw the IK resolves) and `modified` (the frame differs from the requested one). `filter` records the margin, the geometry pin and the commit that produced the file.

The filtered output never moves faster than the requested move at the same frame, except for a release floor of 25 mm/s and 30°/s that shrinks near the shell. The player also refuses a filtered file that moves faster than 1.25× its requested sibling's maximum.

`summary.txt` lists, per move, the frames modified, the minimum clearance before and after, and the frames where the request was unreachable or saturated at a joint limit. For those frames, the filtered file holds what the robot would really do (the previous pose, or the pose at the joint limit).

**fear1 is excluded from S0.** The player refuses both versions; the files are retained for offline comparison only. Its targets keep 7.9 mm on the coarse meshes, so at 8 mm the filter adds well under 1 mm of clearance. Its larger deviations, up to 10.5 mm, are lag behind the request after unreachable frames, not extra distance from the shell. That does not address the observed contact from overshoot, so playing it would risk replaying a known hit.

Regenerate with `HF_HUB_OFFLINE=1 python experiments/04_filter_v1/export_s0.py --margin 8`.
