---
type: Decision Record
title: "DR-0005: Integrate at three positions: (a) in the app now, (b) in the daemon before IK, (c) before the motors"
description: "In the context of many ways to command a Reachy Mini (SDK apps, REST, WebRTC, recorded moves, joint-space and raw motor commands), facing face tracking and speech wobble that the daemon adds after the app's target, we decided on three integration positions: (a) a package in the app now, (b) a hook in the daemon between its offsets and IK as the main proposal to Pollen, and (c) a cheap last gate between IK and the motors, to protect every app's pose commands without changing the app, accepting that (b) and (c) depend on Pollen."
area: architecture
decision_status: proposed
tags: [decision, integration, daemon, package, pollen]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: plan, resource: "/plan.md", title: "Plan v4, where safeshell sits" }
  - { id: review, resource: "/review_integration_options.md", title: "Review of integration options" }
  - { id: daemon, resource: "/daemon_integration.md", title: "Plugging safeshell into the daemon" }
  - { id: vision, resource: "/vision.md", title: "Vision, three steps" }
---

# DR-0005: Integrate at three positions: (a) in the app now, (b) in the daemon before IK, (c) before the motors

## Context

A first proposal put a filter in the conversation app, just before `set_target()`[^review]. But the
daemon adds face tracking and speech wobble after `set_target()`, inside
`update_target_head_joints_from_ik`: a worst-case wobble removes another 10–20 mm, and a tracking
anchor turns 9 of 22 gestures into collisions. Other apps, the dashboard, recorded moves and the
joint-space commands bypass an app hook, and raw motor packets bypass the IK too[^plan].

## Decision

1. **(a) In the app, now:** the `reachy-mini-safeshell` package. `protect()` corrects known moves,
   `SafePoseFilter` covers live targets. It protects only the app that uses it.
2. **(b) In the daemon, between the offsets and IK:** the full filter on the final pose, with off,
   log and enforce modes and a geometry profile. This is the main proposal to Pollen, and the
   hook is one function in 1.15.1 and 1.16.0[^daemon].
3. **(c) Between IK and the motors:** a cheap check on the joint targets (FK clearance, rods,
   joint margin) for joint-space commands, holding the last safe command; it could live in
   Pollen's Rust motor controller. Last resort, after (b).

## Options

| Option | Why not |
|---|---|
| App-only | misses tracking, wobble and every other input; apps and daemon can run different SDK versions |
| Daemon-only | needs Pollen; nothing for users today |
| A filter in simulation only | the MuJoCo model uses the same coarse meshes, with their known errors |

## Consequences

- **Good:** a path for users now, and one change in the daemon that protects every app's pose
  commands.
- **Bad / cost:** three integrations to keep consistent; (b) and (c) wait for Pollen. Joint-space
  commands skip (b) and need (c), which is not built yet; raw motor packets skip all three.

## Confirmation

`experiments/09_daemon_hook/upstream/daemon_pose_filter_hook*.patch` applies to the daemon; `experiments/09_daemon_hook/e1_daemon_sim.py` runs it in
the mockup simulation (`experiments/09_daemon_hook/results/e1_daemon_sim_*`).

[^review]: [Review of integration options](../review_integration_options.md), option 1.
[^plan]: [Plan](../plan.md), "Where safeshell sits".
[^daemon]: [Plugging safeshell into the daemon](../daemon_integration.md).
