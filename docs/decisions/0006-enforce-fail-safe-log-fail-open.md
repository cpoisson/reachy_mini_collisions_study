---
type: Decision Record
title: "DR-0006: Enforce mode fails safe; log mode fails open"
description: "In the context of a filter inside the robot's control loop, facing errors, late outputs and stale state, we decided that enforce mode is fail-safe (an invalid or late output is rejected and the last validated command is kept, repeated failures latch) while log mode passes the request through, to never let a filter failure pass an unsafe request through, accepting that a failing enforce filter freezes the head."
area: security
decision_status: proposed
tags: [decision, safety, daemon, failure-modes]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: plan, resource: "/plan.md", title: "Plan v4, enforcement semantics" }
  - { id: daemon, resource: "/daemon_integration.md", title: "Plugging safeshell into the daemon" }
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-18" }
---

# DR-0006: Enforce mode fails safe; log mode fails open

## Context

The daemon hook runs on every tick. A filter can raise, overrun its deadline, read stale state, or
find no safe output (every frame of understanding1 is out of reach of the IK). The daemon itself
already holds the previous joints when IK fails. A filter that stops filtering on error would let
the move it was correcting play unfiltered[^plan].

## Decision

1. **log mode:** pass the request through and log; on any error, fail open. It is for watching a
   new profile or build without changing motion.
2. **enforce mode, fail-safe:** an invalid or late output is rejected and the last validated command
   is retained. Repeated failures latch the filter and report it; recovery is explicit.
3. Activation seeds from the measured state. An unreachable seed gives no output and waits for the
   first reachable request; it is not an error.
4. The default is log; enforce is opt-in, and an unknown geometry profile never enforces.

## Options

| Option | Why not |
|---|---|
| Fail open in enforce mode | a bug or overrun lets the unsafe move through |
| One mode | either no safe way to trial a build, or no protection |

## Consequences

- **Good:** for the pose commands that reach the hook, a filter error or overrun does not let the
  unsafe request through (joint-space commands need the gate (c) of DR-0005, not built yet); log mode lets an
  operator try a build on the robot first.
- **Limit:** a held output is not rechecked against the current lag history, so a hold is not a
  guarantee (see DR-0002).
- **Bad / cost:** a failing enforce filter holds the head until recovery; each failure path needs
  its own test.

## Confirmation

Exceptions, deadline overruns, stale state and the unreachable seed are tested in the native filter
and the daemon adapter (`experiments/08_native_cost/tests`, `tests/`); PR #36 fixed five enforce-mode paths[^notes].

## Open

The daemon adapters (`reachy_collision/daemon_hook.py`, `experiments/09_daemon_hook/upstream/*.patch`) do not yet do all of this:

- the patch defaults to `off`, not `log`;
- the hook does not receive the measured pose, so it seeds from the request, also after a gap;
- after a gap of more than 100 ms the adapter reseeds, which clears a latch without an explicit
  recovery;
- pipelined, a late result is not rejected: the previous output is held meanwhile, then the late
  result is used when it arrives.

[^plan]: [Plan](../plan.md), "Enforcement semantics".
[^notes]: [Lab notebook](../log.md), 2026-12-18.
