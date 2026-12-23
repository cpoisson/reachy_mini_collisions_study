# 12 Guard rate: what rate should SafeShell's `guard` assume?

**Question.** `guard(robot, rate_hz)` wraps an app's calls in SafeShell's live filter, which counts each call as one
tick of `1/rate_hz` seconds. Apps rarely know their real loop rate. How much does a wrong rate cost, and should
`guard` use the time elapsed between calls instead of a fixed rate (cpoisson/reachy-mini-safeshell#33)?

**Conclusion.** A wrong rate costs some clearance, and using the elapsed time did not do better overall. `guard` keeps
a fixed rate, 50 Hz by default, and warns when the app's loop runs elsewhere. Record:
[DR-0013](../../docs/decisions/0013-guard-defaults-to-50-hz.md).

- **A wrong rate costs clearance** (`results/summary.md`). Given too low, it costs mainly the head; too high, mainly
  the rods. On a steady 50 Hz loop, a rate 10 % low makes the head miss its rule in every realisation on curious1,
  dance2, dance3 and helpful1; 20 % high gives dying1 a rod contact in every realisation.
- **50 Hz is close to the right value on a loop like the daemon's, not perfect.** On a simulated loop running at 46 to
  52 Hz, 50 Hz instead of its correct rate (48.5 to 48.9 Hz) changes the predicted contacts by −0.2 on the head and
  +0.8 on the rods, counted over 24 moves as shares of five realisations. No move gains a contact in every realisation, but
  reprimand2's rods go from 1 realisation in 5 to 5.
- **50 Hz given to other loops.** Against the correct rate, on a steady loop at 30 Hz it adds +0.6 head / +3.6 rod
  contacts (one move in every realisation), at 60 Hz +3.8 / +0.2 (three moves), at 100 Hz +8.2 / +3.4 (seven moves).
- **The elapsed time failed the gate fixed before the runs** (`results/elapsed/summary.md`). Against a fixed-rate
  filter given the correct rate (the mean rate on uneven loops), on 7 moves, 10 loop schedules and 5 realisations, it
  makes 30 new predicted contacts and resolves 52. It does better on loops that change speed, pause or burst (4, 1 and
  0 new contacts against 14, 12 and 11 resolved), worse on a steady 30 or 100 Hz loop (7 and 8 new against 3 and 0
  resolved). The mean rod clearance lost near the shell is 0.33 mm at 100 Hz, above the gate's 0.3 mm. Not adopted.
- **Decided by the owner (2026-12-22).** `guard` defaults to 50 Hz, close to the daemon's own 50 Hz loop and the rate
  the filter was calibrated at, and warns when the measured rate is more than about 10 % off. More precision was judged
  over-optimisation for an alpha.

**What this relaxes.** The rule set before the runs rejected a fixed 50 Hz, because it asked that a rate wrong by a
factor of two be harmless, and it is not. The owner relaxed that rule: an app whose loop is far from 50 Hz gets a
warning, not protection against the error.

**How far this goes.** Everything is predicted by the tracking model; nothing ran on the robot. A contact here is a
predicted violation of the head rule or the rod criterion, often by a fraction of a millimetre, not an observed touch.
The filter given the correct rate has some too: side_to_side_sway's rods, and dying1's head on some loops. Not tested:
the elapsed time against a wrong fixed rate, which is the comparison an app without a known rate would face; and the
handling of pauses and bursts on its own, without the rest of the elapsed-time change.

| | |
|---|---|
| Commands | below |
| Runtime | the reports: seconds; the rate grids: about 30 min on 8 Mac cores (estimated); the elapsed grids: not recorded (two Linux machines) |
| Inputs | the emotions library in the Hugging Face cache, the dances library, `reachy_mini` 1.16.0; SafeShell built from source |
| Needs the robot | no |
| Outputs | `results/` (the rate experiment) and `results/elapsed/` (the elapsed-time prototype): the runs (`*.jsonl.gz`), `summary.md` and `summary.json`, validation and timings |

## Method

- **Moves.** 28: the study's labelled and typical moves, the five fastest library moves and two retract moves. Four
  of them rest on the shell by design (waiting, mini-deep-sleep, toc-toc-toc, sleep); their contacts are not counted.
  The elapsed-time gate uses 7 moves near the shell, then all 28 on six schedules.
- **Loops.** Steady at 30, 50, 60 and 100 Hz; a santa_factory-like loop (sleep 1/60 s plus 2.6 to 5.0 ms, so 46 to
  52 Hz); 10 and 30 ms alternating. The elapsed-time gate adds a cold start, a 50→60→46 Hz switch, a 0.2 s pause and a
  burst of calls 1 ms apart, each near the move's closest approach to the shell. Five realisations each: the phase of the
  calls or the random seed.
- **Scoring.** The requests are sampled at the call times and stepped through the filter, directly (rate experiment)
  or through `guard` with a fake robot and clock (elapsed time). Each output is held until the next call, resampled at
  400 Hz, and the motion the robot reaches is predicted with the tracking model. A run is compared with the run of the
  same realisation given the correct rate.
- **Validation** (`results/validate.json`). The scorer reproduces the 39 verdicts of SafeShell's
  `tests/data/causal_reference.json` within 0.006 mm. Scoring at 800 Hz instead of 400 Hz changes the losses by up
  to 0.23 mm. A 1 nm change in the requests moves a single move's minimum by up to 2.4 mm, which is why counts are
  over five realisations.
- **Machines.** The rate grid was split by move across a Mac and two Linux machines (aarch64, x86_64), the elapsed
  grid across the two Linux machines; every comparison stays on one machine, and each row records it. A cross-check of
  210 runs on the three machines changed no verdict.

## Reproduce

SafeShell must be built from source at the stated commit, in a separate environment (Python 3.12, a Rust toolchain;
`requirements-lock.txt` is the Mac's set). `rate_experiment.py` also runs on later versions; the elapsed-time prototype
exists only at its commit. From the study's root:

```sh
git clone https://github.com/cpoisson/reachy-mini-safeshell ../safeshell
```

The rate experiment, at SafeShell `afbe52a`:

```sh
git -C ../safeshell checkout afbe52a && pip install -e ../safeshell
export HF_HUB_OFFLINE=1
python experiments/12_guard_rate/rate_experiment.py validate \
    --reference ../safeshell/tests/data/causal_reference.json              # ~1.5 min
python experiments/12_guard_rate/rate_experiment.py grid --rates core     # ~17 min on 8 Mac cores
python experiments/12_guard_rate/rate_experiment.py grid --rates extra    # ~10 min
python experiments/12_guard_rate/rate_experiment.py grid --rates matched --noise nm   # ~2.5 min
python experiments/12_guard_rate/rate_experiment.py grid --moves dying1 helpful1 chicken_peck --schedules jit u50 \
    --out runs_xcheck.mac.jsonl                                            # cross-machine check
python experiments/12_guard_rate/rate_experiment.py timing                # ~1 min, idle machine
gzip -9 experiments/12_guard_rate/results/*.jsonl
python experiments/12_guard_rate/rate_experiment.py report                # results/summary.md, summary.json
```

The elapsed-time prototype, at SafeShell `a7ddffe` (branch `feat/33-elapsed-time`; the runs recorded `eeb95ce`, whose
package code is the same):

```sh
git -C ../safeshell checkout a7ddffe && pip install -e ../safeshell
export HF_HUB_OFFLINE=1
python experiments/12_guard_rate/elapsed_experiment.py main               # 7 moves, 10 schedules
python experiments/12_guard_rate/elapsed_experiment.py wide               # 28 moves, 6 schedules
python experiments/12_guard_rate/elapsed_experiment.py main --grid 100    # diagnostic: a 100 Hz internal grid
python experiments/12_guard_rate/elapsed_experiment.py timing --label elapsed   # also --label fixed; today with SS33_NATIVE=<afbe52a build>
gzip -9 experiments/12_guard_rate/results/elapsed/*.jsonl
python experiments/12_guard_rate/elapsed_report.py                        # results/elapsed/summary.md, summary.json
```

The grids record each machine with `--machine <label>` and the SafeShell commit read from the installed package
(`--commit` overrides it). The two report steps need only numpy and the committed runs; they are in
`python -m experiments.reproduce 12`.
