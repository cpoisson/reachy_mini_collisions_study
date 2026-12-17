# Geometry and kinematics: reachy_mini 1.15.1 vs 1.16.0

The robot's daemon runs 1.15.1 and the apps venv runs 1.16.0, so we compared the two published wheels from PyPI (1.16.0 is the only 1.16.x release so far).

**The geometry and kinematics are identical.** These are byte-for-byte the same in both versions:

- `descriptions/reachy_mini/urdf/` (all three URDFs, the coarse collision meshes and the visual meshes)
- `descriptions/reachy_mini/mjcf/`
- `assets/kinematics_data.json` (motor arm and rod lengths, branch positions, head z offset)
- `assets/config/hardware_config.yaml` (motor limits)
- `kinematics/analytical_kinematics.py` and the `reachy-mini-rust-kinematics>=1.0.3` requirement
- `SLEEP_HEAD_POSE` and `INIT_HEAD_POSE` in `reachy_mini.py`
- `update_target_head_joints_from_ik` in `daemon/backend/abstract.py`, where a daemon-side filter would sit (same source text, after tracking and wobble and before IK)

So the `pollen-coarse` profile has the same pin under both versions (`sha256 4e9b7747…ddaf2`), and the 6D tables and all clearances in this repo apply to both.

What did change and might matter later:

- **Command plumbing.** The dispatch of `set_body_yaw`, `set_speech_offsets` and similar commands moved out of `abstract.py` into a new `daemon/commands.py`, and the WebSocket server moved from `io/` to `daemon/`. A daemon patch (ticket E1) must target the 1.16 layout if the robot is upgraded.
- **Emotions dataset revision.** In 1.16.0 the daemon refreshes the cached default datasets to their latest revision at startup (`refresh_cached_default_datasets` in `motion/recorded_move.py`). This study pins revision `1e0cb803…`. After an upgrade, the robot may play a newer revision than the one checked here, so the S0 demo plays prefiltered trajectories from files rather than through the recorded-move endpoint.
- The rest (apps manager, media, NFC, IMU reading, motor tools) does not touch the head, the shell or the kinematics.

How to reproduce: download both wheels (`pip download --no-deps reachy_mini==1.15.1` and `==1.16.0`), unzip them and run `diff -rq` on `reachy_mini/descriptions`, `reachy_mini/assets` and `reachy_mini/kinematics`.
