# End-to-end test on the robot

Operator checklist for [study issue #48](https://github.com/cpoisson/reachy_mini_collisions_study/issues/48), not a test result.
Only the operator moves the robot. An app forked from Pollen's conversation app is integrated with the
[SafeShell integration prompt](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/integrate-prompt.md),
then plays risky moves through SafeShell on a Reachy Mini
Wireless (Linux aarch64, Python 3.12, apps venv `/venvs/apps_venv`, `reachy_mini` 1.15.1 daemon). The package is
installed from PyPI, as any user would install it. Commands are run on the robot unless stated otherwise.

## Prerequisites

1. **SafeShell released.** 0.1.0a3 is on [PyPI](https://pypi.org/project/reachy-mini-safeshell/)
   ([publishing guide](https://github.com/cpoisson/reachy-mini-safeshell/blob/main/docs/publishing.md)).
2. **Smoke install on the robot, in a throwaway venv** (the apps venv is not touched):

   ```sh
   python3.12 -m venv /tmp/safeshell-smoke && . /tmp/safeshell-smoke/bin/activate
   pip install "reachy-mini-safeshell==0.1.0a3" "reachy_mini==1.15.1"
   safeshell-check dying1; echo $?                     # "Verdict: hits the model (plain move)", then 1
   python -c "import reachy_mini_safeshell as s; f = s.SafePoseFilter(); print(f.filter, f.backend)"   # predictive native
   safeshell-bench                                     # live cost per tick on the CM4
   deactivate
   ```

   The [CM4 run of 0.1.0a1](../experiments/08_native_cost/results/cm4_bench_0.1.0a1.txt) measured 2.0 / 8.1 / 20.7 ms (p50 / p99 / max).
   Delete `/tmp/safeshell-smoke` afterwards.
3. **App integrated**, on the development machine, with the prompt. Its tests pass, including the new
   `check()` test, and the agent's report lists what stays uncovered.

## Install into the apps venv, without upgrading what is there

```sh
P=/venvs/apps_venv/bin
$P/pip list --format=freeze > ~/apps_venv_before.txt          # snapshot, and the rollback reference
$P/pip install -c ~/apps_venv_before.txt reachy-mini-safeshell
$P/pip list --format=freeze | diff ~/apps_venv_before.txt -     # only ">" lines (additions)
```

`-c` pins every package already in the venv to its current version. pip installs the package and only the
dependencies that are missing, and it refuses rather than changing anything already there. numpy is left alone.

```sh
$P/python -c "import reachy_mini_safeshell as s; f = s.SafePoseFilter(); print(s.__version__, f.filter, f.backend)"
# 0.1.0a3 predictive native
$P/python -c "import reachy_mini_safeshell as s; t = s.adjust('dying1'); print(t.meta['filter'], t.meta['geometry'])"
# predictive pollen-fine
```

To roll back, uninstall the package and the `>` lines of the diff.

## The test

Restart the app after the install. For each move, play it with the app (ask for it, or trigger the tool) and
note what you see and hear. Risky moves from the study (`dying1`, `dance2`, `dance3`, `side_peekaboo`,
`fear1`, `lonely1`, `helpful1`, `headbanger_combo`, `side_to_side_sway`) and a few typical ones (`curious1`,
`yes1`, `welcoming2`) for expressiveness.

| Check | Expected |
|---|---|
| Risky moves | No knock, no scraping. A light touch at the bottom of a move is acceptable |
| Typical moves | Same amplitude and speed as without the package: no visible slowing or clipping |
| Live motion (`move_head`, `sweep_look`, idle breathing) | Smooth; no stalls or jerks at 60 Hz |
| While speaking with face tracking on | Note any contact. Tracking and wobble are added by the daemon, after the app's filter, so they are not covered (expected gap) |
| Sleep and wake-up | Unchanged: they run in the daemon |
| App log | No safeshell error (`guard` did not load) and no loop-rate warning. "The head holds" (over 0.5 s) only near the shell |
| Slow moves that rest on the shell (`waiting`, `mini-deep-sleep`), started near their first pose | Reach their end pose, resting gently on the shell; not held up at the margin |
| CPU | The app keeps its loop rate (`top`: no core pinned at 100 % by the app) |

Write the results in study issue #48: each move with its outcome, what stays uncovered, and the installed
versions (`pip list | grep -i -E "safeshell|numpy|reachy"`). What this test covers for the first time:
SafeShell inside a real app. Its live filter has run on the robot only from the study's own pages
([experiment 11](../experiments/11_stock_meshes/README.md), [experiment 13](../experiments/13_slow_contact/README.md)).
