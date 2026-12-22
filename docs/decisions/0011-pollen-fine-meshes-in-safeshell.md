---
type: Decision Record
title: "DR-0011: Ship SafeShell on Pollen's fine collision meshes; keep rim60 as the study's reference"
description: "In the context of apps installed from the robot's dashboard, facing a shell shape (rim60) that each user had to build before SafeShell protected anything, we decided to use the fine collision meshes shipped with reachy_mini in SafeShell and to keep rim60 as the study's reference, to protect an app as soon as it is installed, accepting slightly more change to the motion and margins calibrated on another shape."
area: architecture
decision_status: accepted
tags: [decision, geometry, meshes, safeshell]
generated: { by: pi/claude-opus-5-6, at: 2026-12-22T12:30:00Z }
sources:
  - { id: exp, resource: "/../experiments/11_stock_meshes/README.md", title: "Experiment 11, stock meshes" }
---

# DR-0011: Ship SafeShell on Pollen's fine collision meshes; keep rim60 as the study's reference

## Context

rim60 follows the visual shell most closely, but it has to be built with CoACD on each machine. An app installed from
the dashboard never ran that step, so its head was not protected.

## Decision

SafeShell uses Pollen's fine shell blocks with the exact head hull, and drops rim60 and its build
(cpoisson/reachy-mini-safeshell#32). The study keeps rim60: its results, calibrations and figures were made with it.
Decided by the owner after comparing both on the robot.[^exp]

## Options

| Option | Why not |
|---|---|
| rim60, built on each machine | an extra step or six more packages; no visible gain on the robot |
| Pollen's coarse meshes | miss contacts on helpful1, enthusiastic2 and relief2 |

## Consequences

- **Good:** nothing to build; seven shell pieces instead of 60.
- **Bad / cost:** the motion changes slightly more (1.51 mm on average against 1.31 mm offline). The filter's margins were
  calibrated on rim60 and are unchanged.
- **Open:** slight touches remain on the robot with both shapes, accepted to keep the moves expressive
  (cpoisson/reachy-mini-safeshell#31).

## Confirmation

The owner's comparison on the robot, one session, not blind and not recorded move by move; `experiments/11_stock_meshes`
offline.

[^exp]: [Experiment 11](../../experiments/11_stock_meshes/README.md).
