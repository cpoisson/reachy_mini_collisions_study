# 07 Trajectory optimisation: correct a known move as a whole

**Question.** For a move known in advance, does a correction of the whole trajectory, optimised on the predicted
measured pose, keep more of the move than the per-tick filter?

**Conclusion.** Yes, for known moves: optimised dying1 keeps a velocity correlation of 0.92 against 0.65 with the
per-tick filter, with amplitudes of 0.83–0.99, at about 196 s of optimisation per move on the Mac. It cannot handle
live offsets (face tracking, speech wobble), so the per-tick filter stays as the safety net. The predicted minimum was
optimistic by 1.2–3.8 mm on the robot. Records: [trajectory optimisation](../../docs/trajectory_optimisation.md),
[DR-0002](../../docs/decisions/0002-per-tick-filter-and-whole-move-optimisation.md).

| | |
|---|---|
| Needs | recorded data only |
| Inputs in git | the emotions dataset and dances library, `experiments/03_lag_tracking/results/overshoot_model.json` (per-motor lag model), the native extension of [08](../08_native_cost/README.md) for the per-tick baseline |
| Inputs not in git | none |
| Runtime (Mac M2 Pro) | about 3.5 min per move (196 s for dying1, recorded in its JSON); the plot a few seconds |
| Outputs | `results/optimisation_<move>.{json,npz}` (metrics and trajectories), `results/optimisation_<move>.png` (figure), `demo/s0/<move>.optimized.json` (played by the live UI) |

## Reproduce

```sh
HF_HUB_OFFLINE=1 python experiments/07_trajectory_optimisation/optimize_trajectory.py dying1
HF_HUB_OFFLINE=1 python experiments/07_trajectory_optimisation/optimize_trajectory.py headbanger_combo
python experiments/07_trajectory_optimisation/plot_optimisation.py dying1     # needs matplotlib (in the lock)
```

The JSON records the wall time and the commit it ran on; the runner leaves those out, compares the numbers with a
1e-6 tolerance and does not compare the figures: `python -m experiments.reproduce 07`.
