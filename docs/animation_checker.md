# Animation checker

`reachy-collision-check` tells you whether a Reachy Mini move brings the head into the shell, where, and by how much. It checks the **commanded targets** against a model of one unit's shell. It cannot see overshoot, lag, or what the robot adds at run time. Treat a verdict as a strong hint, not a guarantee.

```
reachy-collision-check dying1                      # emotion or dance name
reachy-collision-check my_move.json                # emotions-dataset file (time + set_target_data)
reachy-collision-check run.json                    # reachy-collision-trajectory/1 file
reachy-collision-check dying1 --propose-fix fixed.json
reachy-collision-check --all-library --allow-retract
```

Without installing the package, use `python -m reachy_collision.check` instead. Emotion names need the Pollen emotions dataset (`pip install -e .[moves]`).

## Reading the report

```
[plain move]
  min clearance -42.8 mm -> hits the model
         time (s)  min mm piece          at worst frame: roll  pitch   z mm
      0.90-  1.00     0.2 piece_10                     19.1°  -3.8°   -3.8
      1.72-  5.66   -42.8 piece_10                     30.0°  22.5°  -24.9  HIT
Verdict: hits the model (plain move)
```

- **Clearance** is the distance between the head and the nearest shell piece, in mm. Negative means the head goes through the model of the shell, which on the robot is a contact.
- **Risky ranges** are runs of frames below the margin (3 mm with the default `rim60` model, 5 mm with `pollen-coarse`). `HIT` marks a range that goes below 0. The *piece* is the shell part that limits the move. The roll, pitch and z are the head pose at the worst frame, relative to the body.
- **Verdicts:** `OK` (always above the margin), `near the margin` (below the margin, never below 0) and `hits the model` (below 0).
- **Simulated sections** (`--anchor`, `--wobble`) are separate and labelled *simulated*. They show what happens if face tracking holds the head at a tilted anchor (`face-down-left` / `face-down-right`: pitch 10°, yaw ±20°) or if speech wobble is added. The wobble is a bound, not a prediction: every axis at full amplitude (6.75 / 5.6 / 3.4 mm, 3.4° / 6.8° / 11.3°), tried at all 64 corners of that box, so almost any move reads worse. Use it to find moves with no spare room, not to reject them.
- `--allow-retract` treats Pollen's retract moves (`mini-deep-sleep`, `sleep`, `waiting`, `toc-toc-toc`) as known-safe, down to −2 mm (rim60) or −6 mm (coarse). Their ranges are still listed.
- Moves that ask for joints beyond the motor limits are checked as the commanded pose, so the real robot may do something else there.

Exit code: `0` OK or near the margin, `1` the plain move hits the model, `3` only a simulated finding hits, `2` bad input. `--json` prints the same content as JSON.

## Using the proposed fix

`--propose-fix fixed.json` runs the reference filter, which pushes the head out of the margin and never moves it faster than your original at the same instant (apart from a slow release floor of 25 mm/s and 30°/s). It then smooths the stretches that changed, keeping the margin and the speed rule. The result is written in the emotions-dataset format at 50 Hz, with a description saying it is a proposal.

The checker prints the largest deviation from your move, how many frames changed and when. Then:

1. Run `reachy-collision-check fixed.json` to confirm the result.
2. Play it, or look at both moves side by side, and judge whether the expression survives.
3. If it does, re-record or re-author the affected time ranges by hand using the fix as a guide. Prefer your own edit over shipping the exported file. The filter keeps the head out of the shell, not the intent of the animation.

A large deviation (more than about 10 mm or 10°) means the move asks for something the shell cannot do: reduce the tilt or the z drop in that range at the source.

## Library scan

`--all-library` checks every emotion and dance (dances: four cycles) and prints a table sorted by worst clearance. Dance results depend on the installed `reachy_mini_dances_library` version. With `--anchor` or `--wobble`, the table also shows the worst simulated clearance. Without `--allow-retract` the four retract moves show as hits.
