# 06 Rods: do the Stewart rods hit the shell, and how do we guard them?

**Question.** Besides the head, do the Stewart rods and the motor horns touch the shell, and what test keeps them off
the lip without blocking the moves?

**Conclusion.** The horns never reach the shell (at least 4.9 mm away). Rods 3 and 4 reach the back lip while the head
is still 14–30 mm away. Distance alone cannot separate the labelled runs, but approach speed can: hits approach the lip
at 90 mm/s or more, no-hits at 29 mm/s or less. The rule kept in filter v2: c ≥ min(8 mm, τ·max(v − v₀, 0)) + 0.3 mm
on the predicted rod pose. Records: [Stewart rods](../../docs/stewart_rods.md),
[DR-0004](../../docs/decisions/0004-rods-as-a-second-step.md).

| | |
|---|---|
| Needs | recorded data only (the shock recordings and the retest logs were made on the robot by `robot/record_shocks.py` and the live UI) |
| Inputs in git | `data/played_2026-12-16/`, the emotions dataset, Pollen's URDF meshes (rods, horns, shell) |
| Inputs not in git | **`logs/ui/*.jsonl`** (live runs) for `rods_eval.py` (its live part), `rod_lip_eval.py`, `rod_recalibrate.py`, `rod_retest.py`; **`data/shocks/`** (IMU and microphone around contacts; the videos of those sessions may show the operator's hand) for `analyze_shocks.py`. **Not published.** |
| Runtime (Mac M2 Pro) | rods_eval about 8 min on 10 cores (docs); the others under a minute each (estimated) |
| Outputs | `results/stewart_rods.{json,txt}` (rods and horns on the labelled and live runs), `results/rod_lip_eval.{json,txt}` (the cheap lip test against the exact meshes), `results/rod_recalibration.{json,txt}` and `results/overshoot_model_rods.json` (rod lag model refitted on every 1× run, used by filter v2), `results/rod_retest.json` (measured rods in the retests), `results/shocks.json` (contact peaks) |

`rods_scene.py` is the exact rods-and-horns scene the other scripts share; `presentation/tools/rods_section.py` draws
the deck's rod section from `rod_retest.py`'s frames.

**Status.** `shocks.json` reproduces. `stewart_rods.*`, `rod_lip_eval.*`, `rod_recalibration.*`, `overshoot_model_rods.json` and `rod_retest.json` do not reproduce exactly: they read `logs/ui`, which has grown since they were made, and the run list was not recorded ([#55](https://github.com/cpoisson/reachy_mini_collisions_study/issues/55)).

## Reproduce

```sh
python experiments/06_rods/analyze_shocks.py                                  # needs data/shocks and logs/ui
PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rods_eval.py           # ~8 min on 10 cores; needs logs/ui
HF_HUB_OFFLINE=1 python experiments/06_rods/rod_lip_eval.py                     # needs logs/ui
HF_HUB_OFFLINE=1 python experiments/06_rods/rod_recalibrate.py [--refit]        # --refit rewrites overshoot_model_rods.json
python experiments/06_rods/rod_retest.py                                      # needs logs/ui
```

## The upper lip, checked against the mesh (#56)

**Question.** The rod test searches a table of about 9,000 points (one per degree of azimuth, the lip and the inner
wall every mm down to 25 mm). Could a smooth model replace it (a periodic B-spline lip and a ruled wall), and what
shape must that model have? This first look reads Pollen's visual mesh only (`body_top_3dprint.stl`, one shell).

```sh
HF_HUB_OFFLINE=1 python experiments/06_rods/lip_check.py      # about 5 s; needs matplotlib
```

Outputs in `results/lip_check/` (derived from Pollen's mesh, CC BY-NC-SA, see its `LICENSE.md`): `summary.json`,
`innermost.csv` (per 0.5° of azimuth, the crest and the point closest to the axis), `unrolled.png`, `top_view.png`,
`sections.png`, and `sections_1to1.pdf`, the eight cuts at true scale on one A4 page for checking against the physical
shell (print at 100 %; a 50 mm bar checks the scale).

- **The closest point to the axis is on the top edge.** Per 0.5° of azimuth, within 30 mm below the crest, it lies
  0.9 to 4.4 mm below the crest, never deeper than 8 mm. The table's row 0 is that point at every degree.
- **r(θ) is smooth, z(θ) is not.** The radius of that point varies smoothly with azimuth, but its height jumps by
  1 to 4 mm (near 73°, 140° and 166°): the top of the inner face is near vertical over 1 to 4 mm (at 140°, within
  0.2 mm of the smallest radius over 4.2 mm of height), so the innermost point moves from one facet to another. The
  lip must therefore be a profile, not a point.
- **One straight line per azimuth does not fit the wall.** Fitted through the table's rows from the lip down, its
  largest error per azimuth is 0.68 mm at the median and 1.42 mm at worst, and it lies up to 0.55 mm outside the mesh,
  the optimistic side. The wall bends near the top, so the model needs a profile of 2 segments.

Every figure comes from one shell's visual mesh: what the mesh lacks near the top edge (clips, bosses, print
artefacts) is for the operator to check on the shell.

## The smooth lip model against the table (#56)

**Question.** With only the geometry changed (the rod rule of filter v2, its approach-speed margin and per-rod
settings, kept as they are), does a smooth model of the rim keep the rods off the shell as the table does, at the
same expressiveness and for less computation?

**Model** (`reachy_collision/rod_lip.py`, `RodLip(geometry="spline")`, `V2Config.rod_lip_geometry`; Python only,
the table stays the default and the native port refuses the option). Per azimuth, a profile of 2 segments: the
near-vertical top of the inner face, from the crest height down to a knee that holds the lip, then the wall to
26 mm below the crest. Both segments come from two lines that stay inside the mesh's inner face, weighted toward the
innermost samples; their 5 parameters are periodic cubic B-splines in azimuth (45 control points). A rod's distance
is the minimum over the table's ±8° window of exact segment-segment distances (a 1° scan, then 0.1° and 0.01°
around the best). Checked on 1.87 million samples of the mesh's inner face, the model lies at most 0.30 mm outside
the mesh (at 14°, on the rounded crest); that error is subtracted from every distance, so the model is never farther
from the rods than the mesh. A variant subtracts each azimuth's own error (`"spline-local"`).

```sh
HF_HUB_OFFLINE=1 python experiments/06_rods/lip_model_eval.py fit cascade filter control   # about 12 min on 12 cores
HF_HUB_OFFLINE=1 python experiments/06_rods/lip_model_eval.py runs                         # needs logs/ui (not published)
```

Outputs in `results/lip_model/` (derived from Pollen's mesh, CC BY-NC-SA, see its `LICENSE.md`):
`lip_model_eval.{txt,json}`, `sections_model.png` and `sections_model_top.png` (the table and the model on the mesh).

| | result |
|---|---|
| Fit | largest error 0.30 mm outside the mesh (2.4 % of the samples on that side, p99.9 0.13 mm); the model lies 0.18 mm inside the mesh at the median, 0.75 mm at p99, up to 2.1 mm at the crest corner above the lip |
| Rod values of the cascade check (699,588, of which 202,843 within 20 mm) | where a value can bind (table < 8.3 mm, the rule's largest requirement) the model never exceeds the table (largest model − table −0.11 mm), so model ≤ table + fit error holds; within 20 mm the model is 0.42 mm below the table at the median (p1 −0.76). The native stage-1 bounds, built on the table, exceed the model's value 476 times within 20 mm (up to 1.22 mm): a port needs its own stage 1 |
| Filter v2, 107 library moves (labelled and typical included) | table: no predicted head or rod contact. Model: a new predicted rod contact on go_away1 (criterion −1.50 mm, the filter holds 89 ticks and cannot clear it); judged by the model, the table's own outputs of calming1, dying1, go_away1 and reprimand2 become rod contacts. Worst rod criterion on the labelled moves +0.53 → +2.40 mm (dying1) |
| Expressiveness | mean velocity correlation of the 54 modified moves 0.901 → 0.872; 7 moves lose more than 0.05 (go_away1 −0.29, reprimand2 −0.29, calming1 −0.28, boredom2 −0.23, chin_lead −0.20, dying1 −0.15, jackson_square −0.10), none gains; held ticks 317 → 570. side_to_side_sway, dance2, dance3, side_peekaboo: within 0.05 |
| Control | the table lowered by a uniform 0.25 mm costs far less on the same moves (go_away1 0.35, reprimand2 0.72, boredom2 0.56, chin_lead 0.77), and by 0.01 mm it moves go_away1 and boredom2 by ±0.1: these moves sit where the filter is unstable, but the model's loss is one-sided |
| Computation | Python only: 2.2 ms per call against 0.61 for the table (numpy overhead; 59 profile evaluations per rod against the table's search of about 150 points), the rod test's share of the gate time 43 → 69 %. The native cost is not measured |
| Labelled runs | not run: they need `logs/ui`, which is not on the machine that ran this |

The local-error variant does no better (velocity correlation 0.869, 8 moves losing more than 0.05, a predicted head
contact on dance3 after 172 held ticks). **Conclusion: the change is not kept.** Under the current rule, a model
that is never farther than the mesh sits 0.2 to 0.4 mm inside the table at the back lip, where calming1, go_away1,
reprimand2, boredom2, chin_lead and dying1 keep their rods, and the filter pays for it in expressiveness and holds;
the port to Rust is not started. The table remains the reference; the model stays in the code as an option.
Since then ([DR-0009](../../docs/decisions/0009-compute-in-rust-p99-first.md), 2026-12-21), compute prevails and a
loss of motion on rod-limited moves is accepted: the model's gain is to be measured in the package's Rust on the CM4
(cpoisson/reachy-mini-safeshell#12) before a final decision, behind the p99 work.
Every figure comes from one shell's visual mesh.

`rods_eval.py --report-only` rewrites the text report from the JSON. Check against the committed results:
`python -m experiments.reproduce 06` (the steps whose inputs are absent are skipped).
