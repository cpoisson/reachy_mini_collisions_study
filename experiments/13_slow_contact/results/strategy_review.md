# Final strategy (Fable, after Astra)

**Final strategy: a computed "slow" test replaces the name list; `protect` ships first, live second**

Read-only review at 25a00d3; nothing was run. All of Astra's points are accepted after checking them in the code, except one open choice in section 6.

**1. Slow**
- **Approach:** the request's own head gap closes by no more than 20 mm/s, measured over 60 ms (3 ticks at 50 Hz), on every sample whose later frame has a gap below 6 mm. Entry into the band from outside counts.
- **Why 20, not 25:** gentle labels reach 16 commanded / 18 measured; contact starts at 30 commanded / 37 measured. Astra is right that `head_vfloor_mm_s` (25) is only where the speed margin starts (`HeadRule::need`, v2.rs:786), not evidence of gentle contact. 25 would also free the unlabelled relief2 (21).
- **Sliding:** G6 unchanged, at most 10 mm/s tangential within 2 mm.
- **Depth:** no limit.

**2. Rule**
- **`protect` (`FilterV2::run`, v2.rs:2691):** one decision per move, computed after the `req_t` loop from `self.contact(&req_t[k])`.
  - `allowed` = minimum gap < 3 mm and no fast sample.
  - This covers shaping, `first`, the `clear_seed` guard (v2.rs:2782) and `tick`. `g6` is not touched.
  - `run` sets `flag::ALLOWED` on every tick, frame 0 included (today only `step_inner` does, v2.rs:3316).
- **api.py:221-240:** drop the name test. For a flagged copy, the final check becomes "no deeper than the original's lowest, with a tolerance"; otherwise it stays at 0. Bump `meta3`.
- **Live (`step_inner`, v2.rs:3177):** a per-approach latch, as Astra proposed, instead of my 0.5 s timer.
  - `allowed` = request gap < 6 mm, not latched, and at least 3 gap samples.
  - A fast sample sets the latch. It clears only when the request gap is back at 6 mm or more, or on `reset`.
  - `seed_measured` (v2.rs:2848) seeds the gap history with the measured pose, so a jump from there counts as fast.
  - With no measured seed, the first tick is never allowed. I confirmed that with `prev` empty, `first` would otherwise send an in-contact request as is.
  - The gap is computed before `steady()` and the history advances on steady returns. `mark_gap` clears it.
  - `g6` caps its catch-up at 20 mm/s. This bounds min(head, rod) below 5 mm, not head speed everywhere.

**3. What ships**
- **Now:** the `protect` rule, and the name list deleted everywhere.
  - Deleted: `KNOWN_SAFE_RETRACT` (lib.rs:42, safeshell-py lib.rs:806), the `allow_tags` default and key, api.py:232/371, check.py:25/142/226. The tests that name the moves are updated.
  - `tag` stays in the signatures and is ignored.
- **In between, live:** with no list, an unprotected waiting sent through `guard` is held at the margins. `play(protect(move))` gives the validated result, because protected frames pass as they are.
- **Next:** the live latch, and a measured reset in `play` for unprotected moves.
- **Later:** per-contact episodes in `protect`, for moves that mix fast and slow approaches.
- **Target clearance:** it loses its exemption and keeps ordinary margins, so it lifts these moves. Astra is right that it is not equivalent: `cx.allowed` accepts any candidate with no speed limit (filter.rs:647), and the seed is cleared before the per-tick test (filter.rs:422, 976).

**4. Expected results (ev.md: lowest gap, max closing speed below 6 mm)**

| move | gap mm | speed mm/s | `protect` | live, after the second step |
|---|---|---|---|---|
| waiting | −6.20 | 16 | allowed, same path as today's tag | allowed from a measured seed |
| mini-deep-sleep | −6.11 | 12 | same | same |
| toc-toc-toc | −6.02 | 9 | same | same |
| wake-mini-up | −6.20 | 18 | newly allowed, no longer lifted | allowed |
| lonely1 | −7.87 | 33 | margins, as today | latched at its fast sample |
| side_peekaboo | −9.11 | 63 | margins | latched |
| headbanger_combo | −5.78 | 294 | margins | latched on entry |
| fear1 | 5.41 | 54 | margins: fast, and never below 3 mm | latched on entry |

Over all 44 rows, no other move has a gap below 3 mm and a speed of 20 or less; relief2 (21) stays on margins.

**5. Acceptance**
- **Offline, `protect`:**
  1. Classify the 107 moves on effective poses: exactly the four qualify.
  2. The three validated moves match their tagged baseline, first pose included. I expect them identical since `g6` is untouched, but approximate agreement is the criterion.
  3. Every other move is unchanged.
  4. wake-mini-up: first frame kept, and predicted head slack and rod gate on its output where the request gap is 6 mm or more.
- **Offline, live:** replay the library without tags from a measured seed.
  - the three moves against today's tagged output;
  - fast reversals and deep holds (dying1) stay latched;
  - the switch back to margins while touching: prediction history is skipped while allowed (v2.rs:1796), so the release is not guaranteed;
  - an unseeded first tick is refused;
  - a fast move followed by waiting;
  - query budget with one more query per tick.
- **Robot:** the feel of wake-mini-up, the tremor on waiting, and the live transitions.
- **Motor side:** a sustained-load or current limit on the head motors is needed to bound a static press. I did not verify that one exists.

**6. For you to settle**
- **After a fast move that ends with the head asked to stay down:** with Astra's latch the head stays lifted until the request rises clear and comes back slowly. If waiting follows such a move without a reset, it stays lifted until its own request rises above 6 mm. The alternative is to also re-arm when the move changes, so the next move settles at 20 mm/s or less, however deep that request is. I recommend Astra's version now, and the re-arm only if the "fast move then waiting" replay shows waiting lifted.
- **Live in between:** confirm that live waiting without a protected copy may be held at the margins until the second step ships. The only alternative is to hold the list deletion until the live latch is ready.


# Compute addendum: step chosen for live too, no ramp

**Verdict: on compute, the step wins on the live path, and it conflicts with the ramp in the 18 to 30 mm/s zone.** I recommend the step for live as well as `protect`. This reverses my earlier suggestion to build live directly as a ramp. All counts below are read from the code at 25a00d3; no timing has been measured for this change.

**What can be reused (live)**
- **The request's gap: already computed every tick.** `final_tick` calls `contact_or_bound(tr, report_mm())` (v2.rs:2501). `report_mm` is 3 + `cascade_band_mm` (10) = 13 mm, so the value is exact below 13 mm and a cheap stage-1 bound above. That covers the 6 mm band.
- **It is also computed earlier in each branch:** `shape_inner` (`s_a`, v2.rs:3016) on the normal path, and `g6` (`c_goal`) on the allowed path. Hoisting that one call to the top of `step_inner` and passing the value down adds no geometry query. It removes a duplicate whenever the 4-entry memo has evicted it.
- **The approach speed:** a difference of gaps stored 3 ticks apart; a ring of 4 floats.
- **The steady shortcut:** when the request is unchanged, the gap is the cached one. The latch only needs the ring advanced, which is arithmetic.
- **IK:** `effective` already runs one per non-steady tick; the trigger adds none.

**Extra work per live tick**

| | step | ramp |
|---|---|---|
| trigger | 0 queries, 0 IK, 0 predictions | same for the target floor; +1 regional query per tick for the exact head floor, or 0 with a conservative bound |
| slow contact, typical | `g6`: 1 IK + 1 exact contact, no prediction, no shaping | w = 0: same as step. 0 < w < 1: the full normal tick, prediction and shaping on |
| slow contact, worst | `g6` bisection: 8 evaluations, so 8 IK + up to 10 exact contacts | the gate refuses every tick while the request is below the blended gap: projection (4 iterations) + 4 bisections, each a full evaluation with prediction |
| at rest in contact | steady shortcut applies: no geometry at all | w = 0: same. w > 0: never steady |
| rods kept on | not included | +about 9 FK per candidate, no GJK |

**Where slow contact makes the filter cheaper or dearer**
- **Cheaper under the step:** an allowed tick skips shaping and all prediction. Shaping alone is up to 7 preview queries and 7 predicted poses. Prediction is about 10 predicted head poses plus the rod series for each candidate.
- **Cheaper at rest:** today an unlisted move resting in contact is held at the margin. The output never equals the request, so `steady` (v2.rs:3156) never fires and every tick goes through refusal, projection, bisection and a hold. Under the step the same pose is steady and costs nothing. This is the most common state of the robot.
- **Dearer, one-off:** when the latch trips in mid-contact, the filter returns to margins from inside them. That is the same refusal path an unlisted move takes today.
- **Dearer under the ramp:** the projections aim at slack 0, not at a relaxed floor (`pymax(floor, 0.0)`, v2.rs:1663). In the middle zone each contact tick would overshoot to the normal margin and bisect back. That is the dearest existing branch, taken continuously.

**The conflict**
- The ramp costs the same as the step at w = 0 and w = 1. It is dearer only between 18 and 30 mm/s, and there it sits on the worst-case branch.
- The CM4 bench already shows a 20.7 ms maximum against a 20 ms loop, so the worst case is the one that matters.
- The ramp's live benefit was tolerance to a noisy sample near the knee. With the step, wake-mini-up (18 commanded) has only 2 mm/s of headroom below 20.
- If relief2 and continuity matter, the ramp can go in `protect` alone, where cost is irrelevant. The price is that `protect` and live would then differ in the middle zone.

**`protect`**
- **Step:** one exact contact per frame for the classification, about 500 for a 10 s move. A move that qualifies then skips shaping and prediction entirely, as a listed move does today.
- **Ramp:** full shaping and prediction for middle-zone moves, the same order as an ordinary move today.

**The one benchmark before merging**
Run the existing `_core/bench.py` on the CM4, before and after, on a live replay without tags at 50 Hz with `max_queries` 600. It reports cost per tick by class (p50, p99, max) and GJK queries per tick. I have not read which moves it replays. The replay must include:
- waiting and mini-deep-sleep, for resting and slow contact;
- lonely1, for the latch tripping in contact;
- dying1.

Pass if p99 and max do not rise, and the count of budget-hit ticks does not rise.
