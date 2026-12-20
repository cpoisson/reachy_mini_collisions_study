# 04 Filter v1: does a per-tick filter keep the margin, and what does it cost in motion?

**Question.** Does a per-tick reference filter (safety slack, projection, the daemon's automatic body yaw, one
acceptance gate with a segment check, hold-last-safe, speed limits) keep every output above the margin on the
labelled runs and the whole library, and how much does it change the moves?

**Conclusion.** Every move that starts outside the margin stays at or above it (minimum slack 0.005 mm) and the output
is never faster than the request. At 5 mm it modifies 7.5 % of the ticks of the no-hit moves and 24.2 % of the library
outside the hits (p99 16.5 mm / 20.8°); fear1 is not caught on targets (7.9 mm), and the Python fallback reaches about
2 ms, hence the native port. On the robot it reduced most contacts but left some (2026-12-17 session), which led to
filter v2. Records: [filter B2a](../../docs/filter_b2a.md), [DR-0002](../../docs/decisions/0002-per-tick-filter-and-whole-move-optimisation.md),
[operator session](../../docs/operator_session_2026-12-17.md).

| | |
|---|---|
| Needs | recorded data only |
| Inputs in git | `data/played_2026-12-16/` (13 labelled runs), the emotions dataset (pinned revision, downloaded) and the dances library, `assets/meshes/shell_rim_60` for the rim60 run |
| Inputs not in git | none |
| Runtime (Mac M2 Pro) | 25 s per pollen-coarse run, 90 s for rim60, 3 s for export_s0 (measured) |
| Outputs | `results/filter_b2a_{m5,m8,rim60_m3}.{txt,json}`; `demo/s0/*.{requested,filtered}.json` and `demo/s0/summary.txt` (the prefiltered moves of the S0 demo, 8 mm) |

**Status.** `filter_b2a_rim60_m3.*` and the `demo/s0` files reproduce. `filter_b2a_m5.*` and `filter_b2a_m8.*` (pollen-coarse) are stale: they were committed before the library's `head_radius_m` fix (cebe4a8), and a rerun gives other per-class counts (dance3 at 5 mm: 43 modified ticks committed, 19 now). They are kept as committed until they are regenerated ([#55](https://github.com/cpoisson/reachy_mini_collisions_study/issues/55)).

## Reproduce

```sh
HF_HUB_OFFLINE=1 python experiments/04_filter_v1/filter_b2a.py --margin 5
HF_HUB_OFFLINE=1 python experiments/04_filter_v1/filter_b2a.py --margin 8
HF_HUB_OFFLINE=1 python experiments/04_filter_v1/filter_b2a.py --geometry rim60 --margin 3
HF_HUB_OFFLINE=1 python experiments/04_filter_v1/export_s0.py --margin 8          # demo/s0/
```

`HF_HUB_OFFLINE=1` reads the emotions dataset from the local Hugging Face cache (drop it for the first download). The
text reports include the wall time of the library pass and the cost per tick class: those lines are timings, not
results. Check against the committed results: `python -m experiments.reproduce 04`.
