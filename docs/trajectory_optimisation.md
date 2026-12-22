# Offline whole-move optimisation

The per-tick filter only sees the current tick. It projects a target once that target becomes unsafe, so it
reacts late, and it then catches up slowly because its output may never move faster than the request. On
dying1 it modifies 89 % of ticks and the move loses most of its expression. On the real robot the head also
overshoots and lags its targets, so a safe target is not a safe measured pose. A library move is known in
advance, so we can correct the whole move at once, against the pose the robot will actually reach.

```
HF_HUB_OFFLINE=1 python experiments/03_lag_tracking/overshoot_model.py                    # fit -> experiments/03_lag_tracking/results/overshoot_model.json
HF_HUB_OFFLINE=1 python experiments/07_trajectory_optimisation/optimize_trajectory.py dying1         # -> demo/s0/dying1.optimized.json, experiments/07_trajectory_optimisation/results/optimisation_dying1.{json,npz}
uv run --no-project --with matplotlib --with numpy python experiments/07_trajectory_optimisation/plot_optimisation.py dying1   # -> experiments/07_trajectory_optimisation/results/optimisation_dying1.png
```

## Tracking model (1×, fitted on the 2026-12-17 live UI logs)

Every telemetry sample in `logs/ui/` holds the daemon's joint targets (its IK of the commanded pose) and the
measured joints. The model works in joint space. Each motor gets a dead time followed by a second-order lag.
Joint 0 is the body yaw, so its fit is the body-yaw lag. A static affine offset of the six Stewart motors is
then added (q += K q + b), which accounts for load and compliance at tilted poses. Samples in contact
(measured clearance < 0 mm) are left out. The fit uses 10 simple-page runs of dying1 and headbanger_combo
(original and filtered); the 4 runs from 17:51–17:52 are held out.

| motor | dead time | ω (rad/s) | damping | held-out RMS: target as measured → lag → lag + static |
|---|---|---|---|---|
| body yaw | 57 ms | 36.7 | 1.95 | 3.01° → 0.31° → 0.31° |
| Stewart 1–6 | 20–48 ms | 18–56 | 0.81–0.88 (6: 1.93) | 5.5–18.8° → 1.9–3.9° → 1.6–2.9° (R² 0.96–0.98) |

The motors are close to critically damped: the step overshoot is about 1 %. The "overshoot" seen live is
mostly lag (20–60 ms of dead time, then a 35–55 ms time constant). After a fast stroke the target has already
turned back while the head is still at the extreme. One motor also falls short of its target when the head is
heavily tilted. In dying1's final slump, Stewart 2 stays 5–10° short of its target.

Clearance is computed in the body frame, from the six Stewart motors only. The shell turns with the body, so
the body-yaw lag turns the head in the world but does not move it relative to the shell. The prediction is
the forward kinematics of the predicted joints.

Fit quality on clearance, during playback of the held-out runs (measured clearance vs predicted):

| run | measured min | predicted min | commanded min | RMS out of contact: predicted / commanded |
|---|---|---|---|---|
| dying1 filtered, coarse | 3.2 mm | 5.6 mm | 8.0 mm | 2.4 / 3.6 mm |
| dying1 filtered, rim60 | 0.6–0.8 mm | 1.9 mm | | 2.4 mm |
| headbanger_combo filtered, coarse | 5.0 mm | 8.6 mm | 9.0 mm | 2.9 / 8.7 mm |
| headbanger_combo filtered, rim60 | 1.6 mm | 5.4 mm | | 4.1 mm |
| headbanger_combo original, coarse | 2.6 mm | 0.8 mm | −2.6 mm | 2.4 / 12.3 mm |

The prediction is much closer to the measured clearance than the commanded targets are. Its minimum is still
**optimistic by about 1.2 mm on dying1 and 3.8 mm on headbanger_combo (rim60)**.

## Optimisation

* Variables: a cubic B-spline correction (one knot every 0.1 s) per head axis in the body frame (x, y, z,
  roll, pitch, yaw), added to the original. The body yaw, antennas and timing are unchanged.
* Cost: squared deviation in mm and degrees, plus the deviation of its velocity (weight 0.02 s²), with head
  yaw weighted 10×. A stiff term stops any axis from going further from neutral than the original: the
  optimiser may reduce motion, never exaggerate it. The clearance penalty pushes along the clearance
  gradient, so only the axes that bring the head to the shell move.
* Constraint (quadratic penalty raised 1 → 10⁴): rim60 + exact head hull ≥ 3 mm (+0.3 mm buffer) on the
  targets and on the predicted measured poses (daemon IK → tracking model → FK). Joint limits are kept 2°
  inside, on the targets and on the predicted joints. Frames out of IK reach start shrunk toward neutral.
  The solver is scipy L-BFGS-B, with an exact gradient through the linear model and the IK/FK Jacobians.
* Checks before export: IK and joint limits on every target; library speed caps; ≤ 1.25× the original's
  speeds; then the live UI's own plan check on the exported file (its geometry and margin on every frame and
  segment, plus pollen-coarse for the live segment check).

## Results (1×; per-tick filter = pollen-coarse 8 mm, as on the live UI)

dying1 (284 ticks, optimisation 196 s on the Mac):

| | min target rim60 / coarse | min predicted rim60 / coarse | ticks modified (> 1 mm or 1°) | max deviation | velocity correlation mean (min) | peak lag | amplitude ratio x y z roll pitch yaw |
|---|---|---|---|---|---|---|---|
| original | −42.8 / −38.0 | −42.2 / −39.3 | 0 % | 0 | 1 | 0 | 1 |
| per-tick filter | 2.8 / 8.0 | 1.9 / 5.6 | 89 % (83 %) | 38.1 mm, 44.7° | 0.65 (0.07) | 80 ms | 0.77 0.60 0.58 0.84 0.80 0.64 |
| optimised | 3.3 / 5.1 | 3.3 / 5.3 | 98 % (79 %) | 32.9 mm, 34.6° | 0.92 (0.76) | 0 ms | 0.89 0.98 0.83 0.99 0.84 0.98 |

headbanger_combo (422 ticks, 311 s):

| | min target rim60 / coarse | min predicted rim60 / coarse | ticks modified (> 1 mm or 1°) | max deviation | velocity correlation | amplitude z, pitch |
|---|---|---|---|---|---|---|
| original | −4.9 / −2.6 (75 frames out of IK reach) | −1.4 / 2.3 | 0 % | 0 | 1 | 1, 1 |
| per-tick filter | 6.3 / 9.0 | 5.4 / 8.5 | 94 % (90 %) | 5.6 mm, 16.1° | 0.93 | 0.82, 0.75 |
| optimised | 3.3 / 6.0 | 4.8 / 7.9 | 100 % (92 %) | 5.2 mm, 5.0° | 0.99 | 0.73, 0.90 |

On dying1 the optimised move keeps the timing (0 ms peak lag) and the velocity profile (0.92 vs 0.65). Its
amplitudes are 0.83–0.99 of the original, against 0.58–0.84 for the filter. The deviation that remains is
mostly the final slump, which the original holds 40 mm inside the shell. The optimised slump keeps
roll ≈ 10° and pitch ≈ 6°, where the original has 28° and 22° (see `experiments/07_trajectory_optimisation/results/optimisation_dying1.png`). Almost
every tick changes a little, because the spline correction is smooth.

Plots: `experiments/07_trajectory_optimisation/results/optimisation_dying1.png`, `experiments/07_trajectory_optimisation/results/optimisation_headbanger_combo.png` (axes over time,
targets solid and predicted measured dotted, then rim60 clearance).

## Limits

* The model's minimum clearance is optimistic, by 1.2 mm on dying1 and 3.8 mm on headbanger_combo (rim60,
  filtered runs). With a 3 mm margin, dying1 should stay about 2 mm clear, but headbanger_combo's prediction
  of 4.8 mm may mean about 1 mm on the robot: light contact is still possible there. Raising `--margin`
  costs little on dying1: at 6 mm the velocity correlation stays 0.92 and the amplitudes are 0.77–0.98
  (predicted min 6.3 mm rim60, 8.1 mm coarse).
* It is one unit, at 1×, fitted on two moves. Moves with other loads may tilt the head differently.
* The model leaves out rods/horns ([stewart_rods.md](stewart_rods.md)) and contact dynamics.

## Live UI

The simple page shows **Whole-move optimisation** and **Original → Whole-move optimisation** when `demo/s0/<move>.optimized.json`
exists for the selected move. They behave like the other buttons: 1×, measured abort off (logged), checked
entry, return to neutral, STOP. The file is checked before play with its own geometry and margin (rim60,
3 mm), the library speed cap and the 1.25× bound; each streamed segment is also checked with pollen-coarse
at the plan's own minimum − 0.1 mm. Logs: `logs/ui/<time>_<move>_opt.jsonl`.
