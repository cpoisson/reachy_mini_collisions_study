# reachy-mini-safeshell

**Community project, not affiliated with or endorsed by Pollen Robotics.**

Reachy Mini's head can hit the rim of its body shell during fast or low moves (several moves of Pollen's
emotions and dances libraries do). This package keeps the commanded head poses a few millimetres away from a
convex model of the shell. It works offline on whole moves and per tick on live targets, from a Reachy Mini app.

* `protect(move)` returns a filtered copy of a library move, a dataset file or your own trajectory. The timing stays
  the same; only the frames that come too close change. Results are cached on disk.
* `check(move)` says whether a move is OK, near the margin or hits the model, and where.
* `SafePoseFilter` filters live targets one tick at a time, before `set_target`.
* `play(traj, mini)` plays a trajectory through the reachy_mini SDK; `to_dataset(traj)` writes the emotions-dataset format.

## Install

```sh
pip install "reachy-mini-safeshell[geometry]"           # add ,native for the fast per-tick filter
python -m reachy_mini_safeshell.build_geometry          # once: builds the shell model (5-10 s)
```

The package ships no mesh. The shell model is built on your machine from the meshes inside your installed
`reachy_mini` package, stored in your user cache directory and checked against the study's reference
(identical source meshes, and clearances within 0.5 mm on 400 test poses). Without the build, the package
falls back to Pollen's coarse collision blocks, with a warning.

## Example

```python
from reachy_mini import ReachyMini
import reachy_mini_safeshell as safeshell

print(safeshell.check("dying1"))                 # report: hits the model, where and when
traj = safeshell.protect("dying1")               # filtered copy, cached on disk
with ReachyMini() as mini:
    safeshell.play(traj, mini)                   # goto the first frame, then set_target at 50 Hz

f = safeshell.SafePoseFilter()                   # live targets: one call per tick
pose, body_yaw = f.step(head_pose, body_yaw)     # then mini.set_target(head=pose, body_yaw=body_yaw)
```

`protect` uses filter v2 by default: it predicts the pose the motors will actually reach (they overshoot and lag)
and also keeps the Stewart rods off the rim. `SafePoseFilter` is filter v1, which only sees the targets. Its cost per
tick on an M2 Pro Mac is about 27 µs with the native wheel and 0.3 ms (up to 150 ms on hard ticks) in Python.

## Platforms

Reachy Mini Wireless runs apps on the robot (Linux aarch64). Reachy Mini Lite runs them on your computer.

| platform | distances | native wheel | shell model build |
|---|---|---|---|
| Linux aarch64 (Wireless, Raspberry Pi), Linux x86_64 | coal | yes | yes |
| macOS arm64 | coal | yes | yes |
| macOS x86_64 | coal | yes | no CoACD wheel: copy a built cache, or use the coarse fallback |
| Windows x86_64 | pure NumPy (no coal wheel), about 25x slower | yes | yes |

Python 3.12 is tested; 3.13 has all the wheels but is untested. On Python 3.14 there is no coal wheel yet, so the
pure-NumPy distances are used. Windows on arm64 is not supported because `reachy_mini` does not install there. The CI
workflow runs protect, check and one filter tick on each platform of the table, with and without the native wheel.

## Limits

* **Apps don't see what the daemon adds.** Face tracking, speech wobble and the motors' tracking lag are added after
  `set_target`, inside the daemon. A protected move is protected for the targets your app sends. `check(...,
  anchor=..., wobble=True)` simulates the worst case, but nothing in an app can enforce it.
* **Tested on one robot with one shell**, a Reachy Mini Wireless. The geometry is assumed to be the same on the Lite
  (the `reachy_mini` package ships one model for both). If you own a Lite and see contacts, please open an issue.
* It reduces the risk of contact; it doesn't guarantee it can't happen. The margins come from a small set of labelled
  runs. Pollen's retract moves (sleep, `waiting`, `mini-deep-sleep`, `toc-toc-toc`) are allowed to go slightly
  inside the model, slowly, because the real robot rests there.
* Built for `reachy_mini` 1.15.1 and 1.16.0, which have identical geometry and kinematics. The dependency bound moves
  only after a new SDK release has been checked.

## Licence

The code is Apache-2.0. The shell model built in your cache is derived from Pollen Robotics' Reachy Mini design
files, which Pollen publishes under Creative Commons BY-NC-SA. That is why it is built locally and not
distributed, and it stays under Pollen's terms. Pollen Robotics and Reachy Mini are Pollen's names. This is an
independent community project, not affiliated with or endorsed by Pollen Robotics.

Source, study and issue tracker: https://github.com/cpoisson/reachy_mini_collisions_study
