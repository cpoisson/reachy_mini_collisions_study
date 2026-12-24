# 13 Slow contact: can approach speed replace the list of resting moves?

**Question.** SafeShell lets four moves rest on the shell because of their names. Can it let any slow approach touch
instead, and how slow is slow, from what the owner judged on the robot?

**Answer: yes.** With the rule below, the three library moves on the list come out as they did with it,
and one more move, `wake-mini-up`, starts at rest on the shell. The code is in SafeShell since 0.1.0a3
(cpoisson/reachy-mini-safeshell#44). On the robot, the owner found the resting moves
"perfect", live and filtered ahead of time.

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
| Live: margins back for 0.5 s after a fast sample | `lonely1` and others come back down to the shell, with predicted contacts on release |
| Margin growing smoothly from 18 to 30 mm/s | In that range every live tick would take the filter's dearest path, already 20.7 ms at worst on the CM4 for a 20 ms loop |

Live, a fast approach keeps its margins until the head is 6 mm away again, **or its target has been slow for 2 s**. The
reviews had left the second part out; the replay showed it was needed. Without it, `waiting` played right after another
move stayed off the shell to its end. With 2 s it is at rest within 4 s, and none of the 107 moves changes. With 1 s,
five moves change (`results/rearm_delay.txt`).

Two independent model reviews (Fable, then Astra, then Fable) led to this: `results/strategy_review.md` is their final
text. Its compute counts are read from the code, not timed.

## Before and after on the 107 library moves

SafeShell `25a00d3` against the branch, offline (`results/library_before_after.md`). `protect` is the former name of
`adjust`:

- `protect`: only `wake-mini-up` changes. It starts at rest and stays within 3 mm of the
  original (15 mm before).
- Live, without names: the three resting moves match what `main` sent with their names; `wake-mini-up` rests, and
  `grid_snap` for 0.4 s at its start. No predicted rod contact, before or after.
- Cost per live tick on the CM4, motors off, 14 moves: p50 1.2 ms (1.8 before), p99 4.4 (9.4), max 8.8 (12.1), for a
  20 ms loop (`results/cm4_before_after.txt`, `results/timing_cm4_final_*.json`).

The table in `results/library_before_after.md` was taken before two later changes: the 2 s rule, which changes no library
move, and the lift-off below.

## Leaving the shell

A rehearsal on Pollen's simulated daemon showed the head still at -38 mm at the end of the return to neutral after
`waiting`. The margins' gate refuses any step that lowers the clearance, and the sliding limit held the head back. Now
the sliding limit applies only while the head is not lifting off, and the gentle rule stays until the head itself is
clear. The return follows its target within 5 mm (`release.py`). Holds not linked to slow contact remain, fewer than
before (`stuck_scan.py`, cpoisson/reachy-mini-safeshell#49).

## Session on the robot

`session_player.py` serves a page on the robot to play the moves live, adjusted or original, and to note what is seen.

The owner played 77 runs (`results/robot_session.md`). `mini-deep-sleep` and `toc-toc-toc` are "perfect" live and with
`adjust` (then `protect`), and `waiting` right after `headbanger_combo` too. `wake-mini-up` is a "gentle contact", accepted or not: to
ask. `waiting` alone has no note. Live, other moves still show rod contacts or lose fluidity, with or without this rule
(cpoisson/reachy-mini-safeshell#50).

A second run with cpoisson/reachy-mini-safeshell#51 took the frozen ticks of `headbanger_combo` live from 80 to 5
(`stutter.py`). The owner finds it better, with a slight stutter left (cpoisson/reachy-mini-safeshell#52).

## Reproduce

```sh
pip install reachy-mini-safeshell     # or from its repository
HF_HUB_OFFLINE=1 python experiments/13_slow_contact/approach_speed.py
```

The library table needs only the package. The table of recorded runs needs `logs/ui`, which is not published.

`replay.py OUT.json` replays the library with the installed package: run it on each version, then `compare.py`.
`timing.py`, `sequence.py`, `speeds.py` and `rearm.py` use it too; the last one needs a version with `slow_rearm_s`.
