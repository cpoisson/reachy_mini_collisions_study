# 05 Filter v2: check the pose the robot will reach

**Question.** Does a filter that checks the predicted measured pose (lag model, look-ahead shaping), with the refined
rim60 geometry, a regional head rule and a second step for the rods, remove the contacts filter v1 left, while keeping
the moves expressive?

**Conclusion.** On the labelled moves, every residual v1 contact becomes "no predicted contact" with v2 (head slack
at least −0.0 mm), retract poses are allowed with a gentle approach, and fidelity improves (fear1 velocity correlation
0.82 → 0.98, side_peekaboo y amplitude 0.81 → 1.00). On the robot, with the coupled tracking model and the head
approach-speed rule (PR #45), it removed or reduced the contacts on the moves retested; light touches remain that the
operator accepted for now. The calibration is fitted on the labels it reproduces: nothing is held out. Records:
[filter v2](../../docs/filter_v2.md), [DR-0002](../../docs/decisions/0002-per-tick-filter-and-whole-move-optimisation.md),
[DR-0003](../../docs/decisions/0003-predict-the-lag.md), [operator session](../../docs/operator_session_2026-12-17.md).

| | |
|---|---|
| Needs | recorded data only |
| Inputs in git | `data/labels_operator_2026-12-17.jsonl` (operator labels), `data/played_2026-12-16/`, the emotions dataset and dances library, `reachy_collision/filter_v2_config.json`, the lag models of [03](../03_lag_tracking/README.md) and [06](../06_rods/README.md); the native extension of [08](../08_native_cost/README.md) for filter v1 and the v2 geometry queries |
| Inputs not in git | **`logs/ui/*.jsonl`, not published**: `v2_calibrate.py` and `head_rule_calibrate.py` read the live runs of the operator session; `v2_eval.py` does not need them |
| Runtime (Mac M2 Pro) | v2_eval about 1.5 min on 10 cores, v2_calibrate 8 s, head_rule_calibrate about 4.5 min (measured) |
| Outputs | `results/filter_v2_eval.txt`, `results/filter_v2_eval_all.json` (`v2_eval.py`); `results/v2_calibration.json` (regional head bias, #30); `results/head_rule.{txt,json}` (head approach-speed rule, #42) |

**Status.** `filter_v2_eval*` differs from a rerun by hundredths of a millimetre on the predicted clearances (dying1 original: −8.78 mm committed, −8.73 mm now); the verdicts were not compared line by line. `v2_calibration.json` and `head_rule.*` do not reproduce exactly: they read `logs/ui`, which has grown since, and the run list was not recorded ([#55](https://github.com/cpoisson/reachy_mini_collisions_study/issues/55)).

## Reproduce

```sh
HF_HUB_OFFLINE=1 python experiments/05_filter_v2/v2_eval.py --labelled --library   # ~2.5 min on 10 cores
python experiments/05_filter_v2/v2_calibrate.py                                     # needs logs/ui
HF_HUB_OFFLINE=1 python experiments/05_filter_v2/head_rule_calibrate.py             # needs logs/ui, ~2 min on 7 workers
```

`v2_eval.py` also writes `results/filter_v2_eval_{labelled,library}.json`, which are not committed (the `_all` file holds
both). Check against the committed results: `python -m experiments.reproduce 05`.
