# S0 demo trajectories

Prefiltered trajectories for the early robot demo (ticket S0). Each move has two files:

- `<move>.filtered.json`: the output of the reference filter (`docs/filter_b2a.md`) with the coarse geometry and a conservative 8 mm margin. This is the only version to play on the robot.
- `<move>.requested.json`: the dataset targets the filter received, resampled at 50 Hz. It is for side-by-side comparison in the viewer. Never play it for a move with `"known_hit": true`.

Format (`"schema": "reachy-collision-trajectory/1"`): `frames` at 50 Hz, each with `t` [s], `head` (4×4 world head pose in metres, as passed to `set_target(head=...)`), `body_yaw` [rad, the value to pass to `set_target`], `antennas` [rad], `clearance_mm` (coarse-mesh clearance at the body yaw the IK resolves) and `modified` (the frame differs from the requested one). `filter` records the margin, the geometry pin and the commit that produced the file.

`summary.txt` lists, per move, the frames modified, the minimum clearance before and after, and the frames where the request was unreachable or saturated at a joint limit. For those frames, the filtered file holds what the robot would really do (the previous pose, or the pose at the joint limit).

**Before playing fear1:** its filtered version differs from the requested one by at most 1.2 mm and 0.9°. Its targets keep 7.9 mm on the coarse meshes, and the observed contact came from the robot overshooting its target. At 8 mm the filter barely changes it, so playing it would amount to replaying a known hit unfiltered. Leave it out of S0 or decide on a larger margin for it first.

Regenerate with `HF_HUB_OFFLINE=1 python export_s0.py --margin 8`.
