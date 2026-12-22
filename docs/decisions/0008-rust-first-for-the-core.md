---
type: Decision Record
title: "DR-0008: Write the core once, in Rust, in the package crate"
description: "In the context of a filter kept in three implementations (the Python reference, the study's Rust port and the package crate), facing a port, a parity run and an explanation of the mismatches for every change, we decided that code which runs at playback or decides a safety verdict is written once, in Rust, in the reachy-mini-safeshell crate, and that the study calls it through the bindings, to remove the ports and the parity upkeep, accepting slower first drafts of a filter idea and experiments recorded with the Python filters that stay tied to frozen code."
area: architecture
decision_status: accepted
tags: [decision, rust, native, process, parity]
generated: { by: pi/claude-fable-5-2, at: 2026-12-22T09:42:35Z }
sources:
  - { id: dr2, resource: "/decisions/0002-per-tick-filter-and-whole-move-optimisation.md", title: "DR-0002, cost: two modes to keep in parity" }
  - { id: v2, resource: "/filter_v2.md", title: "Filter v2, native port" }
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-22" }
---

# DR-0008: Write the core once, in Rust, in the package crate

## Context

Filter v2 exists three times: `reachy_collision/filter_v2.py` (the reference until this
record), `experiments/08_native_cost/src/v2.rs` (the study's port) and `crates/safeshell` in the
`reachy-mini-safeshell` package, which is Rust only (its DR-0001). Each filter change was written in Python
first and then ported (#41, #44). Keeping the copies aligned takes two parity experiments
([08](../../experiments/08_native_cost/README.md), [10](../../experiments/10_parity_safeshell/README.md)) and
golden vectors pinned in the package[^dr2][^v2]. The comparisons are noisy: in experiment 10, 37 of 45 moves
match within 0.1 mm / 0.1°, and the others differ as much as two Python runs whose requests differ by 1 nm,
so a mismatch has to be explained, not just fixed. The owner decided on 2026-12-22 to stop prototyping the
core in Python[^notes].

## Decision

1. **The core is written once, in Rust, in the package crate.** The core is what runs at playback or decides
   a safety verdict: clearance, tracking-model prediction, the filters, the checker, the daemon hook. A new
   filter rule or a fix goes to the crate directly; the study measures it through the Python bindings.
2. **Python stays for offline tooling:** fitting the models, the geometry build, plots, the live UI, the
   experiment scripts. A throwaway sketch of an idea in Python is fine; it is deleted or rewritten in Rust
   before it produces a result the study cites.
3. **The crate is the reference from this record on.** The robot sessions validated the trajectories played
   and the model that predicted them, not the language that computed them, and experiment 10 shows the same
   filter on both sides: building blocks equal to round-off, verdicts identical on 45 of 45 moves with the
   package's defaults, and the moves that differ differ as much between two Python runs 1 nm apart. The Python
   filters are frozen as a historical record (no new feature, their golden vectors kept); the crate in
   `experiments/08_native_cost` is to be replaced by a dependency on the package.

## Options

| Option | Why not |
|---|---|
| Keep the Python reference and port each change | the cost described above, paid at every change |
| Everything in Rust, tooling included | CoACD and trimesh have no maintained Rust equivalent; fitting and plots gain nothing |
| Keep Python as the reference until a robot session with the Rust filter | the parity record already shows the same filter; a session would test the trajectories, not the language |

## Consequences

- **Good:** one implementation to change and to review; no port issues; the parity experiments become a
  one-off record; the experiments run faster (experiment 10: per-move times sum to 62 s in Rust, 262 s in Python).
- **Bad / cost:** a first draft of a filter idea takes longer to write than in numpy; the study's results depend
  on a pinned version of the package; the experiments recorded with the Python filters stay tied to frozen code.

## Confirmation

No new filter feature lands in `reachy_collision/filter*.py` from this record on; #41 and #44 close against
the package crate, not the study's port. Open, whichever implementation computes the moves: the causal mode
(cascades, pipelined hook) played on the robot, and the blind validation session before any "safe" claim
(ticket V3 in [plan.md](../plan.md)).

[^dr2]: [DR-0002](0002-per-tick-filter-and-whole-move-optimisation.md), "Consequences".
[^v2]: [Filter v2](../filter_v2.md), "Native port".
[^notes]: [Lab notebook](../log.md), 2026-12-22.
