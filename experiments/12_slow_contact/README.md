# 12 Slow contact: can approach speed replace the list of resting moves?

**Question.** SafeShell lets four moves rest on the shell because of their names. Can it let any slow approach touch
instead, and how slow is slow, from what the owner judged on the robot?

**Status: in progress.** The speeds are measured and the rule is chosen. The code is being written
(cpoisson/reachy-mini-safeshell#44); the before/after comparison, the CM4 timing and the robot session are missing.

## How slow is slow

Fastest approach over 60 ms while the head is less than 6 mm from the shell (`results/approach_speed.md`):

| Move | Owner's label | Commanded | Measured, original move |
|---|---|---|---|
| `waiting` | gentle, acceptable | 16 mm/s | 13–14 mm/s |
| `mini-deep-sleep` | gentle, "same as waiting" | 12 mm/s | 13–18 mm/s |
| `lonely1` | contact | 33 mm/s | 39–50 mm/s |
| `headbanger_combo` | heavy contact | 294 mm/s | 240–269 mm/s |

Nothing he labelled lies between 18 and 33 mm/s. Unlabelled library moves near the limit: `toc-toc-toc` 9,
`wake-mini-up` 18.5, `relief2` 21.

## The rule chosen

An approach is slow when the requested gap closes at 20 mm/s at most, below 6 mm. The head may then touch and rest,
with the approach and sliding limits already validated on the resting moves. Otherwise it keeps its margins. There is no
limit on depth or force ([DR-0012](../../docs/decisions/0012-speed-not-force.md)).

| Option | Why not |
|---|---|
| Fixed minimums set to zero | At rest the model already reads 6 mm of overlap: the head would still be held up |
| Speed at each instant | It is near zero at every turning point of a fast move |
| 25 mm/s | It adds only `relief2`, which nobody judged |
| Live: margins back for 0.5 s after a fast sample | A fast move that stops low (`dying1`) could then sink onto the shell. The approach stays fast until the head moves away instead |
| Margin growing smoothly from 18 to 30 mm/s | In that range every live tick would take the filter's dearest path, already 20.7 ms at worst on the CM4 for a 20 ms loop |

Two independent model reviews (Fable, then Astra, then Fable) led to this: `results/strategy_review.md` is their final
text. Its compute counts are read from the code, not timed.

## Reproduce

```sh
pip install reachy-mini-safeshell     # or from its repository
HF_HUB_OFFLINE=1 python experiments/12_slow_contact/approach_speed.py
```

The library table needs only the package. The table of recorded runs needs `logs/ui`, which is not published.
