---
type: Decision Record
title: "DR-0002: Correct known moves as a whole; keep the per-tick filter as the live safety net"
description: "In the context of protecting both library animations and live poses, facing a per-tick filter that reacts late and catches up slowly (89 % of dying1's ticks modified), we decided to correct a known move as a whole, with look-ahead, and to keep a causal per-tick filter for what cannot be known in advance (tracking, wobble, live targets), to keep rhythm and peaks where we can, accepting two modes of the filter to maintain."
area: architecture
decision_status: proposed
tags: [decision, filter, expressiveness, optimisation]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-17 end of day" }
  - { id: optim, resource: "/trajectory_optimisation.md", title: "Offline whole-move optimisation" }
  - { id: v2, resource: "/filter_v2.md", title: "Filter v2" }
---

# DR-0002: Correct known moves as a whole; keep the per-tick filter as the live safety net

## Context

The first filter (B2a, v1) sees one tick at a time. It projects a target once it is unsafe, so it
reacts late, and it then catches up slowly because it may never move faster than the request. On
dying1 it modifies 89 % of ticks and the move loses most of its expression[^optim]. On the robot, v1
removed most contacts but cost y amplitude on dying1 and side_peekaboo and broke the retract
poses[^notes]. A library move, though, is known before it plays.

## Decision

1. A known move (library, recorded, generated) is corrected as a whole before it plays, with
   look-ahead: the correction starts before the request becomes unsafe and rejoins it smoothly
   (filter v2 full mode, `protect()`)[^v2].
2. A causal per-tick filter stays, for what is only known at run time: face tracking, speech
   wobble, live targets, the daemon hook (filter v2 causal mode).
3. Both modes share one gate and one set of margins. They do not give the same guarantee: when the
   causal mode exhausts its query budget it holds the previous output without rechecking it, and a
   replay reached a slightly negative predicted head slack that way[^v2].

## Options

| Option | Why not |
|---|---|
| Per-tick filter only | late and slow to catch up; the moves lose their rhythm and amplitude |
| Whole-move optimisation only (B-spline correction, L-BFGS) | best fidelity (dying1 velocity correlation 0.92 against 0.65), but 196 s per move and no answer for live offsets |

## Consequences

- **Good:** known moves keep their peaks and timing; live inputs are still protected.
- **Bad / cost:** two modes to keep in parity (Python and native, full and causal); the causal
  mode is less faithful (22 % of ticks modified against 19.7 % in full mode).

## Confirmation

`python experiments/05_filter_v2/v2_eval.py --labelled --library` compares v1 and v2 full mode; `python experiments/08_native_cost/v2_eval.py`
compares causal against full mode; `experiments/08_native_cost/v2_parity.py` checks full mode against Python within 0.1 mm / 0.1°.

[^notes]: [Lab notebook](../log.md), 2026-12-17, "What we learned today".
[^optim]: [Offline whole-move optimisation](../trajectory_optimisation.md).
[^v2]: [Filter v2](../filter_v2.md), "What it does" and "Native port".
