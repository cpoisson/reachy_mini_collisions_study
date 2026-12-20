---
type: Decision Record
title: "DR-0001: Check clearance with GJK on convex pieces, not a lookup table, a tilt cone or a plane"
description: "In the context of a head/shell check that must run on every 20 ms tick of the daemon on a CM4, facing the study's original bet that a precomputed lookup table would be the cheapest accurate envelope, we decided to compute the exact signed distance (GJK, EPA when overlapping) between the convex head hull and convex shell pieces, to keep the full range of motion at about 1 % of a tick, accepting a geometry library at run time and a native port for the full filter."
area: architecture
decision_status: proposed
tags: [decision, collision, gjk, geometry, performance]
generated: { by: pi/claude-opus-5.5, at: 2026-12-18T15:48:52Z }
sources:
  - { id: readme, resource: "https://github.com/cpoisson/reachy_mini_collisions_study/blob/main/README.md", title: "Study README, results and verdict" }
  - { id: review, resource: "/review_integration_options.md", title: "Review of integration options, plane-filter evaluation" }
  - { id: plan, resource: "/plan.md", title: "Plan v4, context and A1b" }
---

# DR-0001: Check clearance with GJK on convex pieces, not a lookup table, a tilt cone or a plane

## Context

The study started with one question: what is the most compute-efficient way to enforce a head/shell
envelope on every control tick (50 Hz, 20 ms) of the daemon, and is a precomputed lookup table that
way[^readme]? Contact turned out to be lateral, on the rim, and to depend on tilt, x/y shift and yaw
together, so no low-dimensional envelope holds. On the 36,815 library frames, at 5 mm, the candidates
were measured for cost on the CM4 and for range lost against the mesh reference[^readme][^review].

## Decision

1. The check is the signed distance between the convex head hull and convex shell pieces: GJK when
   apart, EPA penetration depth when overlapping, with a bounding-sphere broad phase per piece.
2. The geometry is a pluggable profile: Pollen's 7 coarse blocks (`pollen-coarse`) and the 60 rim
   pieces decomposed from Pollen's visual shell with the exact head hull (`rim60`)[^plan].
3. Lookup tables are kept only as a possible accelerator for projection, never as the check.

## Options

| Option | Why not |
|---|---|
| 6D lookup table, multilinear | 33 MB, 294 µs on the CM4 in Python: no faster than the exact distance, and a rebuild for every geometry change |
| 6D table, nearest cell | 31 µs, but loses 18.7 % of real motion |
| 4D table (x, y bounded) | loses 68.9 % of real motion: x cannot be bounded away |
| Tilt cone θ_max(direction, z), with or without x/y/yaw terms | 8/13 labels; the deformed cone passes up to ~1,300 of 20,000 held-out poses under the margin |
| Lowest head vertex against a shell plane | loses 84.6 % of real motion; contact is lateral, not under the head |
| Placo self-collision on primitives | 18–31 % of a tick on the CM4, 10/13 labels |

## Consequences

- **Good:** about 1 % of a tick on the CM4 (estimated from 16 µs on the Mac, not measured), 0.05 % of range lost,
  12/13 real labels at 5 mm; no table, no offset to calibrate, and a new geometry is a new profile.
- **Bad / cost:** a geometry library at run time (coal, a NumPy fallback, or the native port); the
  full filter calls it many times per tick, which is what DR-0007 deals with.

## Confirmation

`reachy_collision.Envelope` matches the study's reference within 0.001 mm (golden tests in `tests/`);
After `python experiments/01_envelopes/trajectories.py` and `./build_all.sh` (README, "Reproduce"),
`python experiments/01_envelopes/fit_plane.py --n 70 && python experiments/01_envelopes/plane_eval.py --margin 5` reproduces the GJK rows (and the plane filter's);
`python experiments/01_envelopes/evaluate.py` and `python experiments/01_envelopes/real_eval.py` reproduce the table and proxy rows.

[^readme]: [README](../../README.md), "Results" and "Verdict".
[^review]: [Review of integration options](../review_integration_options.md), "Plane filter evaluation".
[^plan]: [Plan](../plan.md), ticket A1b and its status.
