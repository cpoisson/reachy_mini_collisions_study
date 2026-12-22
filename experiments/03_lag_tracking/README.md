# 03 Lag tracking: where will the head really be?

**Question.** How does the head follow its joint targets at 1×: is the problem overshoot or lag, and can the measured
pose be predicted from the targets already sent?

**Conclusion.** It is lag, not overshoot: dead time 20–48 ms on the Stewart motors and 57 ms on the body yaw, step
overshoot about 1 %; held-out RMS goes from 5.5–18.8° (targets taken as the pose) to 1.6–2.9°. The per-motor model was
0.6–4 mm optimistic for the rods on sway strokes; the coupled model (one rigid head on six servos, #42), fitted on 198
runs of 26 moves and cross-validated by move, replaced it in filter v2. Records:
[DR-0003](../../docs/decisions/0003-predict-the-lag.md), [trajectory optimisation](../../docs/trajectory_optimisation.md)
("Tracking model"), [filter v2](../../docs/filter_v2.md) ("Tracking model").

| | |
|---|---|
| Needs | recorded data only: the live UI's telemetry logs of 2026-12-17 and 2026-12-18 (1×, simple page) |
| Inputs in git | `data/labels_operator_2026-12-17.jsonl`, `reachy_collision/` (rim60 geometry, kinematics) |
| Inputs not in git | **`logs/ui/*.jsonl`, not published** (258 runs, 323 MB of robot telemetry). Every result here is computed from them. The fits glob `logs/ui`: `overshoot_model.json` lists its training runs, `tracking_model.json` only their count (198) and moves |
| Runtime (Mac M2 Pro) | overshoot_model 10 s, tracking_model about 2 min (with cross-validation), prediction_gap 20 s (measured) |
| Outputs | `results/overshoot_model.json` (per-motor model, #30), `results/tracking_model.json` (coupled model, #42), `results/tracking_model_cv.{txt,json}` (validation by move), `results/prediction_gap.{txt,json}` (predicted against measured rods). The library ships copies in `reachy_collision/data/` (kept identical by `tests/test_api.py`) |

The rod channel's per-motor refit, `overshoot_model_rods.json`, is made by `rod_recalibrate.py` in
[06 rods](../06_rods/README.md).

**Status: does not reproduce exactly.** The scripts read every run in `logs/ui`, and that folder has grown since the committed fit (217 runs at 1× today against 198 then). The run list was not recorded, so a rerun fits on other runs. Freezing the inputs is follow-up work ([#55](https://github.com/cpoisson/reachy_mini_collisions_study/issues/55)).

## Reproduce

From the repository root, with the logs in `logs/ui/`:

```sh
python experiments/03_lag_tracking/overshoot_model.py              # -> results/overshoot_model.json
HF_HUB_OFFLINE=1 python experiments/03_lag_tracking/tracking_model.py    # -> results/tracking_model*.{json,txt}
HF_HUB_OFFLINE=1 python experiments/03_lag_tracking/prediction_gap.py    # -> results/prediction_gap.{txt,json}
```

Check against the committed results: `python -m experiments.reproduce 03` (skipped when `logs/ui` is absent).
