---
type: Decision Record
title: "DR-0007: Fit the CM4 with conservative cascades, then pipeline the filter one tick behind"
description: "In the context of filter v2 in causal mode in the daemon on a Raspberry Pi CM4, facing a p99 of 13.9 ms per tick against a 5 ms target, we decided to answer geometry queries through conservative bounds first (head and rod cascades, outputs bit-identical when no query cap binds) and to run the filter one tick behind the control loop on a worker thread (opt-in), to keep the control loop's budget, accepting at least 20 ms more latency and a held output on ticks where the worker is late."
area: architecture
decision_status: proposed
tags: [decision, performance, cm4, native, daemon]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: v2, resource: "/filter_v2.md", title: "Filter v2, native port and CM4 cost" }
  - { id: daemon, resource: "/daemon_integration.md", title: "Pipelined hook" }
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-18" }
---

# DR-0007: Fit the CM4 with conservative cascades, then pipeline the filter one tick behind

## Context

The control loop can give the filter about 5 ms of its 20 ms tick. Native filter v2 in causal mode
measured 13.9 ms p99 on the CM4. The cost was geometry: 11–15 GJK calls per rim60 query near the rim,
times the predicted poses of each gate check; then the rod search, FK and about 270 IK per tick[^notes].

## Decision

1. **Cascades.** Each head and rod query first takes a conservative lower bound (bounding spheres,
   separating axes, capsule bounds); the exact GJK/EPA or rod search runs, best first, only when
   the bound cannot settle the decision. Outputs stay bit-identical when no query cap binds[^v2].
2. **Pipelining, opt-in** (`SAFESHELL_PIPELINE=1`). The filter runs on a worker thread one tick
   behind the control loop; a result not ready is not waited for, the last output is held[^daemon].
   On time, the decisions are those of the inline filter, 20 ms later; when the worker is late, that
   tick's request is not filtered (the last output is held) and the result can come more than one
   tick later.
3. Speedups that change a decision or lower the slack are refused.

## Options

| Option | Why not |
|---|---|
| Per-tick query cap | destroys side_peekaboo and dying1 |
| Coarser horizon tail | reopens the lag-horizon gap |
| Gate at 25 Hz, interpolate between | 40 ms reaction, interpolated midpoints not gated, lower fidelity (velocity correlation 0.863 → 0.834) |
| Cached Jacobians for the FK | no gain, and a boundary decision flipped |

## Consequences

- **Good:** CM4 p99 went from 13.9 to 6.9 ms (head cascade), then 6.1–6.8 ms with the rod cascade
  (maxima 10.6–13.6 ms), on a standalone bench beside an idle daemon (motors on); pipelined, the control loop pays 22–33 µs per call in the Mac simulation.
- **Bad / cost:** +20 ms latency (more when the worker is late), small next to the robot's 20–57 ms
  dead time; more code to keep provably conservative.

## Confirmation

`experiments/08_native_cost/cascade_check.py` (0 violations on 127,377 head poses and 698,874 rod values) and the
`*_changes_cost_only` tests. Open: the pipelined hook inside a patched daemon on the CM4.

[^v2]: [Filter v2](../filter_v2.md), "Native port".
[^daemon]: [Plugging safeshell into the daemon](../daemon_integration.md), "Pipelined, opt-in".
[^notes]: [Lab notebook](../log.md), 2026-12-18.
