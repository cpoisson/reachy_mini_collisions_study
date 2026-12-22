---
type: Decision Record
title: "DR-0013: SafeShell's guard assumes 50 Hz by default and warns when the loop runs elsewhere"
description: "In the context of apps that call SafeShell's guard without knowing their loop rate, facing a live filter that loses clearance when its rate is wrong and an elapsed-time variant that failed its gate, the owner decided that guard defaults to a fixed 50 Hz and warns when the measured rate is more than about 10 % off, to keep the rate the filter was calibrated at for an alpha, accepting predicted contacts on loops far from 50 Hz."
area: architecture
decision_status: accepted
tags: [decision, safeshell, guard, rate, live-filter]
generated: { by: pi/claude-opus-5-5, at: 2026-12-22T23:30:00Z }
sources:
  - { id: exp, resource: "/../experiments/12_guard_rate/README.md", title: "Experiment 12, guard rate" }
---

# DR-0013: SafeShell's guard assumes 50 Hz by default and warns when the loop runs elsewhere

## Context

SafeShell's live filter counts each call as one tick of `1/rate_hz`. Apps rarely know their real loop rate. Offline,
a wrong rate costs clearance: too low mainly the head, too high mainly the rods. Running the filter on the time
elapsed between calls did not pass the gate set before the runs: 30 new predicted contacts and 52 resolved against a
filter given the correct rate[^exp].

## Decision

`guard` defaults to 50 Hz, close to the daemon's own 50 Hz loop and the rate the filter was calibrated at, and warns
when the measured rate is more than about 10 % off. An app can still give its rate. Decided by the owner on
2026-12-22: more precision was judged over-optimisation for an alpha (cpoisson/reachy-mini-safeshell#33).

This relaxes the rule set before the experiment, which rejected a fixed 50 Hz because a rate wrong by a factor of
two was to be harmless.

## Options

| Option | Why not |
|---|---|
| Elapsed time between calls | failed its gate: better on loops that change speed, pause or burst, worse at a steady 30 or 100 Hz |
| Measure the rate, then set it | a rate 5 to 10 % low already gives head contacts; the estimate is unstable on uneven loops |
| Require the app to give its rate | apps rarely know it |

## Consequences

- **Good:** one fixed rate, the one the filter was calibrated at; close to right on a loop like the daemon's (on a
  simulated 46 to 52 Hz loop, no move gains a contact in every realisation).
- **Bad / cost:** on loops far from 50 Hz the filter loses clearance, more at 100 Hz than at 30 or 60 Hz; the warning
  gives the app the rate to pass, it does not correct the error.
- **Open:** the elapsed time was not compared with a wrong fixed rate, and the handling of pauses and bursts was not
  tested on its own.

## Confirmation

Offline only, predicted by the tracking model; nothing ran on the robot.

[^exp]: [Experiment 12](../../experiments/12_guard_rate/README.md).
