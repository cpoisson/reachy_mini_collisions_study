---
type: Decision Record
title: "DR-0003: Check the pose the robot will reach, predicted with a lag model, not only the commanded target"
description: "In the context of a filter that checked commanded targets, facing contacts at 1× on moves whose targets kept 8 mm (fear1 hits at 7.9 mm on its targets), we decided to check the measured pose predicted by a per-motor lag model over a short horizon, to catch contacts that come from the robot lagging its targets, accepting a fitted model that can be wrong for strokes it was not fitted on."
area: architecture
decision_status: proposed
tags: [decision, filter, prediction, lag, tracking-model]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: notes, resource: "/log.md", title: "Lab notebook, 2026-12-17 end of day and night" }
  - { id: optim, resource: "/trajectory_optimisation.md", title: "Tracking model" }
  - { id: v2, resource: "/filter_v2.md", title: "Filter v2, prediction and gate" }
---

# DR-0003: Check the pose the robot will reach, predicted with a lag model, not only the commanded target

## Context

On commanded targets, fear1 (a hit) and downcast1 (a no-hit) both read 7.9 mm: no margin on targets
separates them. Live, dying1 filtered at 8 mm came down to 4.9 mm measured. Fitting the 1× logs showed
lag rather than overshoot: motor dead time 20–48 ms, body yaw 57 ms, step overshoot about 1 %[^optim].
After a fast stroke the target has already turned back while the head is still at the extreme[^notes].

## Decision

1. Every candidate is checked on the measured poses predicted by a per-motor tracking model (dead
   time, second-order lag, static Stewart offset, then FK) over the next 140 ms, with the candidate
   held, and at steady state. The head poses are also checked on a tail up to 320 ms, where the
   step responses peak; the rods are not[^v2].
2. Exception: the retract poses on the allowlist (waiting, mini-deep-sleep, sleep, toc-toc-toc) skip
   the prediction and follow the gentle-approach limits instead.
3. The head keeps a margin on its targets too, so a wrong prediction does not remove all slack.
4. The model's parameters live in the shared config, fitted on labelled robot logs, and are refitted
   when the robot shows a stroke it mispredicts.

## Options

| Option | Why not |
|---|---|
| A larger margin on targets | cannot separate fear1 from downcast1; costs range everywhere |
| Limit the commanded speed | costs expressiveness on every fast move, safe or not |
| Abort on measured clearance | reacts after the fact; holds can settle onto the shell |

## Consequences

- **Good:** v2 fixed lonely1, fear1 and headbanger_combo on the robot; the margins are set on what
  the robot does.
- **Bad / cost:** the model was first fitted on two moves and was 0.6–4 mm optimistic for the rods
  on sway strokes; it had to be refitted on 150 runs. It is fitted on one unit.

## Confirmation

`python experiments/03_lag_tracking/overshoot_model.py` refits the model and reports held-out RMS. It needs the live UI's
robot logs, which are not in the repository; the fitted models are in `experiments/03_lag_tracking/results/overshoot_model*.json`. the operator's retests
are the end-to-end check.

[^notes]: [Lab notebook](../log.md), 2026-12-17.
[^optim]: [Offline whole-move optimisation](../trajectory_optimisation.md), "Tracking model".
[^v2]: [Filter v2](../filter_v2.md), "What it does", step 2.
