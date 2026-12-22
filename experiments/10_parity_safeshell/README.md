# 10 Parity with the package: does reachy-mini-safeshell's Rust filter match the study's?

**Question.** The `reachy-mini-safeshell` package ([cpoisson/reachy-mini-safeshell](https://github.com/cpoisson/reachy-mini-safeshell))
reimplements filter v2 in Rust only. Does it match this study's Python filter v2, the reference, on the same geometry,
parameters and tracking model?

**Conclusion.** The building blocks agree to round-off (step responses 5e-15, rim band 3e-14 mm). On 45 whole moves
(labelled moves, a library sample, the limit sweeps), 37 are identical within 0.1 mm / 0.1°; the safety verdicts are
identical on 45/45, and on 44/45 with the package's target saturation on. The moves that differ differ as much
between two Python runs whose requests differ by 1 nm. Record: `results/parity_safeshell.txt`, and
cpoisson/reachy-mini-safeshell#3; there is no decision record.

| | |
|---|---|
| Needs | recorded data only |
| Inputs in git | `reachy_collision/filter_v2_config.json`, `experiments/03_lag_tracking/results/tracking_model.json`, `assets/meshes/shell_rim_60`, the emotions dataset, the limit sweeps of `demo/sweeps.py`, the native extension of [08](../08_native_cost/README.md) |
| Inputs not in git | the package, installed from its repository at the branch under test (`feat/3-rust-first` for the committed results) |
| Runtime (Mac M2 Pro) | about 1 min with 10 workers (the per-move times sum to 262 s for Python and 62 s for Rust) |
| Outputs | `results/parity_safeshell.{txt,json}`; with `--golden OUT`, the golden vectors the package's Rust tests pin |

## Reproduce

```sh
pip install "reachy-mini-safeshell @ git+https://github.com/cpoisson/reachy-mini-safeshell@feat/3-rust-first"
HF_HUB_OFFLINE=1 python experiments/10_parity_safeshell/parity_safeshell.py
```

## Causal mode: is what SafePoseFilter sends safe?

`causal_check.py` (cpoisson/reachy-mini-safeshell#20) feeds the same 45 moves to the package's live filter, one target
at a time, and judges what it sends with this study's Python and coal, on Pollen's fine meshes (the package's shell)
and on rim60. Record: `results/causal_check.txt`.

| | Fine meshes | rim60 |
|---|---|---|
| Unfiltered moves with a predicted contact | 28/45 | 26/45 |
| Filtered moves with a predicted contact | 4/45 | 4/45 |

The four are the same on both shells:

- `waiting`, `mini-deep-sleep`, `toc-toc-toc`: Pollen's retract moves, which rest on the shell; their tag allows it.
- `sweep_tilt_circle`, a synthetic limit sweep. On the fine meshes the head rule is missed by 0.40 mm (3 ticks): the
  point of the head closest to the shell jumps from azimuth 195 to 202 degrees, where the rule asks for more clearance.
  The head is then 1.4 mm from the shell and moving away. On rim60 it is missed by 1.07 mm (20 ticks), 1.3 mm from the
  shell: the package filters with the fine meshes, and rim60 has its closest point at 213 degrees, where the rule asks
  for more still.

The first run also found a contact on `dying1` (0.04 mm), from two faults in the package's live filter, fixed with that
issue: the tracking model forgot targets older than 0.6 s, and a rod inside its margin also relaxed the head's.

```sh
pip install <checkout of reachy-mini-safeshell>
HF_HUB_OFFLINE=1 python experiments/10_parity_safeshell/causal_check.py    # about 30 s
```

Both scripts assert that they import the installed package, not a copy in the checkout. They are not in the runner: the
package is not part of the locked environment.
