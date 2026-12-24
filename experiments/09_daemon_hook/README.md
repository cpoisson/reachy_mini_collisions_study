# 09 Daemon hook: can the daemon filter every pose command?

**Question.** Can a hook in Pollen's daemon, between face tracking and speech wobble and the IK, filter every pose
command without changing the apps, and at what cost to the control loop?

**Conclusion.** The patch applies to reachy_mini 1.15.1 and 1.16.0. In enforce mode the IK receives exactly the hook's
output: dying1 with wobble goes from −40.6 mm to 5.2–5.6 mm of clearance, and the v1 hook costs 27–66 µs per tick at
p50 in the mockup simulation on the Mac. The v2-causal hook costs 1.7 ms p50 / 3.5 ms p99 there; pipelined one tick
behind, the control loop pays 22–33 µs per call. It has never run on the robot. Joint-space commands skip the IK and
need a last check before the motors, not built. Records: [daemon integration](../../docs/daemon_integration.md),
[SafeShell daemon adapter](../../docs/safeshell-daemon-adapter.md),
[DR-0005](../../docs/decisions/0005-integration-positions.md), [DR-0006](../../docs/decisions/0006-enforce-fail-safe-log-fail-open.md),
[DR-0007](../../docs/decisions/0007-cascade-and-pipelining-for-the-cm4.md).

| | |
|---|---|
| Needs | no robot: Pollen's daemon in mockup simulation on the Mac (port 8123) |
| Inputs in git | `upstream/daemon_pose_filter_hook.patch` (1.16.0) and `upstream/daemon_pose_filter_hook_v1.15.1.patch`, the adapter `reachy_collision/daemon_hook.py`, the native extension of [08](../08_native_cost/README.md), the emotions dataset |
| Inputs not in git | a checkout of [pollen-robotics/reachy_mini](https://github.com/pollen-robotics/reachy_mini) at the tag, with the patch applied and installed |
| Runtime (Mac M2 Pro) | about 2 min per run (three modes: off, log, enforce) |
| Outputs | `results/e1_daemon_sim_{v1.15.1,v1.16.0,v2causal,v2pipelined}/`: `report.txt`, `summary.json`, `marks.json`, the daemon logs, `filter.json`; the raw per-tick `*.npz` are not in git (rebuild with `run`) |

`upstream/` holds the prototype patches used in simulation: generic, off by default, about 85 lines in 3 files, with no
code from this study in the daemon. Nothing has been filed.

## Reproduce

```sh
git clone https://github.com/pollen-robotics/reachy_mini && cd reachy_mini && git checkout v1.16.0
git apply ../reachy_mini_collisions_study/experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch
pip install -e .            # in the study's environment, so the daemon imports reachy_collision
cd ../reachy_mini_collisions_study
python experiments/09_daemon_hook/e1_daemon_sim.py run --out experiments/09_daemon_hook/results/e1_daemon_sim_v1.16.0
python experiments/09_daemon_hook/e1_daemon_sim.py run --filter v2-causal --out experiments/09_daemon_hook/results/e1_daemon_sim_v2causal
python experiments/09_daemon_hook/e1_daemon_sim.py run --filter v2-causal --pipeline --out experiments/09_daemon_hook/results/e1_daemon_sim_v2pipelined
python experiments/09_daemon_hook/e1_daemon_sim.py report experiments/09_daemon_hook/results/e1_daemon_sim_v1.16.0
```

For 1.15.1, check out `v1.15.1` and apply `daemon_pose_filter_hook_v1.15.1.patch`. The results are timings of a live
simulation, so a rerun gives other numbers of the same order; the runner does not rerun this experiment.
