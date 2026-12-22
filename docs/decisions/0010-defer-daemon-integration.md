---
type: Decision Record
title: "DR-0010: Defer daemon integration"
description: "Defer integration into Pollen's daemon: inline filtering exceeds the CM4 budget, and the pipelined prototype predicts new contacts under injected delays or gaps. Keep application-side integration as the current path."
area: architecture
decision_status: accepted
tags: [decision, daemon, cm4, validation]
generated: { by: pi/gpt-6.2-sol, at: 2026-12-18T22:36:14Z }
sources:
  - { id: blockers, resource: "https://github.com/cpoisson/reachy-mini-safeshell/issues/6", title: "SafeShell performance and replay blockers" }
---

# DR-0010: Defer daemon integration

**No-go for now:** do not propose the hook for deployment in Pollen's daemon or run it in `enforce` on a robot. Keep the patch as a research prototype. App-side SafeShell remains the current integration path; this decision does not validate its timing on hardware.

- **Inline:** the standalone CM4 benchmark under load measured 8.1 ms p99 and 20.7 ms max against the filter's 5 ms budget in a 20 ms loop. This was not a measurement of the daemon loop.
- **Pipelined:** in an offline 45-move replay, on-time outputs matched inline one tick later. Injected delays and gaps produced new predicted rod contacts from the commands actually emitted. `dying1` already had a predicted contact inline. No robot ran this replay, and the Python judge also produced an identifiable kinematics artefact, excluded from the comparison. The frequency of real overruns is unknown.

This defers deployment of the experimental pipeline in [DR-0007](0007-cascade-and-pipelining-for-the-cm4.md), not the geometry cascades. Revisit after reproducing and resolving the late/gap failures, checking the emitted sequence against the independent reference, and establishing the filter budget in the full CM4 control loop. Track the blockers in SafeShell [#16](https://github.com/cpoisson/reachy-mini-safeshell/issues/16), [#17](https://github.com/cpoisson/reachy-mini-safeshell/issues/17) and [#18](https://github.com/cpoisson/reachy-mini-safeshell/issues/18).
