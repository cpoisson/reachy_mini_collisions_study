# Operator session, 2026-12-17: manual tests and inspections

One robot (Reachy Mini Wireless, daemon 1.15.1), one shell. All observations below are the operator's, by eye and ear, in front of the robot. The raw labels are in [`data/labels_operator_2026-12-17.jsonl`](../data/labels_operator_2026-12-17.jsonl).

## Manual inspections

- **The shell after a stuck pose.** After the dying1 filtered run that left the head pressed against the back shell block (roll 33°, 0.2 mm in the model), the operator inspected the shell. There was no mark.
- **The retract poses are by design.** `mini-deep-sleep` is a pose designed by Pollen in which the head retracts into the shell. The head can therefore go down inside the shell opening; contact happens laterally against the rim. The same applies to `waiting`, `toc-toc-toc` and the sleep pose.
- **Avoid scratching.** In these retract poses the head must approach the shell gently, without rubbing or hitting. This is the origin of ticket G6.
- **The Stewart rods.** The operator pointed out that the collision model ignored the rods and the motor horns. This led to `docs/stewart_rods.md`.

## Contact labels, first sessions (unfiltered, played through the daemon)

| Move | Observed |
|---|---|
| dying1 | heavy hit |
| dance2, dance3, fear1, lonely1 | hit |
| side_peekaboo | slight hit |
| curious1, amazed1, downcast1, welcoming2, relief1, waiting, proud3 | no hit |

These are the 13 labelled runs of the README, plus the operator's first reports: a "head bang" (headbanger_combo), and a move where the body turns right while the head looks slightly left (helpful1).

## Before/after session at 1× (live UI simple page, filter v1 = pollen-coarse, 8 mm, per tick)

| Move | Without filter | With filter v1 |
|---|---|---|
| dance2 | shell + rod | much better; very light shell contact, mostly a rod |
| dance3 | touches a lot | touches less, shell only |
| lonely1 | touches | touches less; when the head turns left, the bottom of the right cheek touches at the front |
| fear1 | hits hard at the back | still hits hard at the back |
| side_peekaboo | slight contact | no contact, but much less expressive: less amplitude along y |
| headbanger_combo | the back of the head hits hard | much less, but a small clack |
| irritated2 | right cheek | much better, very light: acceptable |
| dying1 | hits strongly | far better, but loses expressiveness, probably the missing amplitude along y |
| scared1 | touches | no contact, a bit less expressive: acceptable |
| helpful1 | right cheek | right cheek on the second movement, small clack: not acceptable |
| amazed1, downcast1 | no visible change | no visible change |
| waiting | touches very slowly: acceptable | **not OK**: the head does not go down, and moves up when it should stay down |
| mini-deep-sleep | same as waiting | **not OK**: same issue as waiting |
| side_to_side_sway | the Stewart rods hit both sides of the shell when moving along y | — |
| yes1, no1, curious1, cheerful1, welcoming2, laughing2, understanding2, thoughtful2, simple_nod, yeah_nod | no visible change | no visible change |

## Interesting cases to keep

- **waiting and mini-deep-sleep.** These are legitimate retract poses with slow contact. A filter must not hold the head up; it should approach gently (G6).
- **side_to_side_sway.** The rods, not the head, hit both sides of the shell on a pure y motion. This is the reference case for the rod model.
- **fear1.** A filter that only looks at commanded targets does not protect it, because of lag/overshoot. It is the reference case for prediction.
- **helpful1 and lonely1 (front-right cheek).** In this region the tops of Pollen's coarse collision blocks sit below the crest of the visual shell.
- **dying1 and side_peekaboo.** They show the expressiveness cost along y.

## Retest with filter v2 at 1× (live UI simple page, same day, evening)

| Move | With filter v2 |
|---|---|
| helpful1 | still touches a little: the corner of the right cheek, mostly on the second movement, while the base rotates |
| lonely1 | OK |
| fear1 | OK |
| headbanger_combo | OK |
| dance2 | the rods still hit |
| side_to_side_sway | the rods still hit |
| waiting | almost perfect; a slight tremor while the head moves down |
| mini-deep-sleep | perfect |
| dying1 (v2) | more expressive than v1 but not there yet; set aside for a next-level improvement |
| dying1 (optimised) | better, not there yet: very small collisions, and the head should end resting down, as if dead |

## Retest after the rod recalibration (filter v2, 1×)

| Move | With filter v2, rods recalibrated |
|---|---|
| dance2 | way better, the rods slightly touch |
| side_to_side_sway | still touches side to side |
| dance3 | only the rods now, slightly, at the back (the head contact is gone) |

## Retest with the rod approach-speed rule (filter v2, 1×)

Sides are given from the robot's point of view.

| Move | With filter v2, rod approach-speed rule |
|---|---|
| side_to_side_sway | touches slightly on the robot's right side |
| dance3 | touches slightly with the robot's left cheek |
| dance2 | touches very slightly, rod side, towards the back |

## 2026-12-18, retest with filter v2 (1×)

| Move | Observation |
|---|---|
| side_to_side_sway | still touches slightly on the robot's right side, at the rods |
| side_peekaboo | lost a bit of its expressiveness and fluidity |
| side_to_side_sway, after PR #39 | still touches a little on the robot's right side, but less (closest measured rod 4.61 mm, against 4.47 before) |

## 2026-12-18, retest with PR #45 (coupled tracking model, head approach-speed rule), 1×

| Move | Observation |
|---|---|
| side_to_side_sway | perfect |
| side_peekaboo | way better, expressive again; the back of the head and the eyes slightly graze (the eye lenses probably stick out of the head collision hull) |
| dance2 | slightly touches (cheek) |
| dance3 | slightly touches |

Operator decision: accept these light touches for now, to keep the expressiveness back, until a better method or finer tuning.
