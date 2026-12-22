---
type: Decision Record
title: "DR-0009: Optimise the shipped Rust filter, p99 first, by comparison until Pollen's requirements are known"
description: "In the context of filter v2's cost on the CM4, facing a 5 ms target with no measured source and Pollen's requirements unknown, the operator decided to measure and optimise the Rust filter of reachy-mini-safeshell (what ships), the contributors to the p99 per tick first and the rest second, to keep the faster option when it adds no predicted contact, and to accept a loss of motion on moves where the rods limit the head, accepting that no pass/fail threshold exists until Pollen states one."
area: architecture
decision_status: accepted
tags: [decision, performance, cm4, native, rods]
generated: { by: pi/claude-opus-5.5, at: 2026-12-21T10:00:00Z }
sources:
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-21" }
  - { id: rods, resource: "/../experiments/06_rods/README.md", title: "The smooth lip model against the table (#56)" }
  - { id: dr7, resource: "/decisions/0007-cascade-and-pipelining-for-the-cm4.md", title: "DR-0007" }
---

# DR-0009: Optimise the shipped Rust filter, p99 first, by comparison until Pollen's requirements are known

Since 2026-12-22, [DR-0008](0008-rust-first-for-the-core.md) makes the package's Rust crate the reference and freezes
the Python filters: it replaces the part of point 1 about the study's Python.

## Context

DR-0007 set a 5 ms budget per tick for the filter inside the daemon's 20 ms control tick. No measurement supports
it, and Pollen's requirements are not known. On the CM4, filter v2 measured a p99 of 6.1–6.9 ms per tick, on a
standalone bench. The slowest ticks come from the head narrow phase and the FK of held and bisected ticks; the rod
test weighs on the median[^notes]. A smooth rod-lip model, built to be never optimistic, costs motion on moves that
keep their rods at the back lip, and its gain in Rust is not measured[^rods].

## Decision

1. **Rust is what ships.** Compute is measured and optimised in the Rust filter of `reachy-mini-safeshell`. The
   study's Python is the prototype and the reference for safety.
2. **Priorities.** P0: the contributors to the p99 per tick (cpoisson/reachy-mini-safeshell#11). P1: the other
   costs, including the rod test (cpoisson/reachy-mini-safeshell#12).
3. **No pass/fail threshold** until Pollen's requirements are known. The better option wins:
   - p99 per tick on the CM4 first, then p50, then the worst tick;
   - an option that adds a predicted contact loses;
   - motion is reported but does not block.
4. **Rods.** On moves where the rods limit the head, a loss of motion is accepted. This relaxes, for the rods,
   point 3 of DR-0007 ("speedups that change a decision or lower the slack are refused").
5. **Measurement conditions on the CM4.**
   - The filter is pinned to one core, with a fixed CPU governor; clock and temperature are recorded.
   - Each option gets at least 3 runs, with the spread shown, and a fresh baseline on `main` comes first.
   - Configurations: daemon stopped; daemon running with motors on, robot idle; one run with a real app.

## Consequences

- **Good:** effort goes to what ships and to the ticks that set the p99. Comparisons are made under one set of
  conditions, so a gain smaller than the spread does not count.
- **Bad / cost:** without a threshold, there is no "done". Accepting rod motion loss can flatten some library moves
  (go_away1, reprimand2, calming1, boredom2, chin_lead, dying1, jackson_square, with the smooth model).

## Confirmation

The CM4 baselines and comparisons in cpoisson/reachy-mini-safeshell#11 and #12. A default changes only after a
robot session that the operator runs.

[^notes]: [Lab notebook](../log.md), 2026-12-21; [filter v2](../filter_v2.md), "Where the remaining time goes".
[^rods]: [06 rods](../../experiments/06_rods/README.md), "The smooth lip model against the table (#56)".
