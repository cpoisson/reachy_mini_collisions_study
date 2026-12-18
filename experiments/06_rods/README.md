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

`rods_eval.py --report-only` rewrites the text report from the JSON. Check against the committed results:
`python -m experiments.reproduce 06` (the steps whose inputs are absent are skipped).
