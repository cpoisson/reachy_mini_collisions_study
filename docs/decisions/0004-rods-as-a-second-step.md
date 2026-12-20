---
type: Decision Record
title: "DR-0004: Check the Stewart rods as a cheap second step, with an approach-speed rule near the lip"
description: "In the context of rods hitting the lip of the shell opening on the robot (side_to_side_sway, dance2), facing a capsule model that quadruples the cost and a distance margin that cannot separate the labels, we decided to test the rods with a cheap rim-lip test applied only after the head check, and to forbid a fast rod near the lip (a clearance that grows with the approach speed, up to 8 mm), to stop rod impacts without holding slow moves away, accepting a rule calibrated on one unit's labels."
area: architecture
decision_status: proposed
tags: [decision, filter, stewart-rods, speed]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: rods, resource: "/stewart_rods.md", title: "Stewart rods and motor horns, retests" }
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-17 night and late night" }
  - { id: v2, resource: "/filter_v2.md", title: "Filter v2, margins and expressiveness" }
---

# DR-0004: Check the Stewart rods as a cheap second step, with an approach-speed rule near the lip

## Context

The operator saw the Stewart rods hit the lip of the shell opening on side_to_side_sway and dance2,
with the head 14–30 mm away. Full rod capsules cost 716 µs per Python check instead of 173 µs and flag
three labelled no-hits[^rods]. On the measured retest poses, distance could not separate the labels
(curious1, a no-hit, comes closer than dance2, a hit), but approach speed could: every hit approaches
at ≥ 90 mm/s predicted, every no-hit at ≤ 29 mm/s[^notes].

## Decision

1. The rods are tested with a rim-lip test (each rod against the lip and inner wall, per degree of
   azimuth), not full capsules. It agrees with the mesh within 0.06 mm[^rods].
2. The rods are a second step: a correction is driven by the rod gradient only when the rods are
   the violated constraint, under the same gate and speed rules as the head[^v2].
3. Near the lip, a rod may not approach fast: it needs a centre-line clearance
   c ≥ min(8 mm, τ × max(v − v₀, 0)) + 0.3 mm, v being the predicted approach speed; τ = 0.15 s and
   v₀ = 20 mm/s, except rod 5 (τ = 0.25 s, v₀ = 0) after the per-side tuning of #30. The calibrated
   form (0.1 s, 20 mm/s) separates 20 rod-hit runs from 30 clear runs. From a start already inside
   this bound, the gate only keeps the slack from getting worse.
4. Rod parameters are per rod in the shared config (rods 3/4 at the back, rod 5 on the right).

## Options

| Option | Why not |
|---|---|
| Full rod capsules in the envelope | 4× the cost, three labelled no-hits flagged |
| A static rod margin of 1.5–2 mm on predicted poses | modifies curious1 (0.47 mm predicted), whose prediction is up to 4 mm off |
| An effective rod radius (4.4 mm) | reproduced the first labels, but the robot still hit at 1× |
| Ignore the rods | they hit on the robot |

## Consequences

- **Good:** rod contacts gone or light on the retests; slow approaches and grazes stay possible, as
  the vision asks; typical moves unchanged.
- **Bad / cost:** slow grazes are allowed by design (static term 0); sway keeps 0.89 of its y
  amplitude; the rule is fitted on one robot, and the real lip position still needs a hand check.

## Confirmation

`experiments/06_rods/rod_recalibrate.py` reproduces the label separation (it needs the robot logs; its results are
committed in `results/`); `experiments/05_filter_v2/v2_eval.py` reports rod slack and
approach speeds per move; the operator's retests close it.

[^rods]: [Stewart rods and motor horns](../stewart_rods.md).
[^notes]: [Lab notebook](../log.md), 2026-12-17 night and late night.
[^v2]: [Filter v2](../filter_v2.md), "What it does", steps 4 and 5.
