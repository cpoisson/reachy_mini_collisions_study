# Plan: from study to head/shell protection

Status: v4.

All findings in this repo come from **one robot with one shell**. They do not imply protection on other units.

## Status (updated 2026-12-17)

| Ticket | State | Notes |
|---|---|---|
| #1 A1 core library | done, merged | 42 A1/B2a tests (76 in the whole suite). The body-yaw fix changes target clearances by ≤ 0.5 mm. On targets, fear1 (hit) and downcast1 (no hit) both read 7.91 mm, so commanded targets cannot separate them. Geometry is byte-identical in 1.15.1 and 1.16.0. |
| #7 B2a reference filter | done; speed fix done | The output must never move faster than the request at the same tick, plus a release floor of 25 mm/s and 30°/s that shrinks to a fifth at the margin. The S0 files had moved up to 4.4× faster than the request; they are now at most 1.00×, checked per tick on the whole library. Slack invariant, gate and segment check are unchanged: no output goes below the margin for moves starting outside it. The cost is fidelity, since the output catches up slowly. 24 % of library ticks are modified at 5 mm (12.9 % before). Confirmed no-hits other than `waiting` are touched on 7.5 % of ticks, only around unreachable or joint-saturated frames, where the unfiltered robot jumps. With `rim60` at 3 mm: 22.7 % modified, p99 11.9 mm / 16.7° outside the hits, retract poses at −0.8 to −1.8 mm, about 2× the coarse cost. fear1 still reads 6.8 mm on targets. |
| #2 A1b refined rim geometry | done | `geometry/`: 60 convex rim pieces (mean gap to the real inner wall 0.56 mm, vs 4.5 mm for Pollen's 7 blocks, which intrude up to 13.7 mm at the back) and the exact hull of the real head. Pollen's 70-vertex hull is stale for 1.15.1: the real head pokes out by up to 7 mm. Known-safe retract poses go from −4.5 to −5.9 mm with the coarse geometry to −0.8 to −1.8 mm with the refined geometry. fear1 stays at +2.7 mm even on the exact visual meshes, so the error is in pose measurement or unit tolerance, not shell shape. Labels at 0/3/5 mm: 11/12/12. Cost is about 53 µs on the Mac (CM4 estimate: about 0.6 ms). A precomputed SDF gives the same verdicts at 30× the cost and misreads deep penetrations, so it is ruled out. Seams (0.9–3.3 mm) are much narrower than the head (≥ 59 mm). |
| #6 A3 native prototype | done, merged | branch `a3-native`: parity vs coal 0.00003 mm, ~10 µs per check on the Mac (3–4× faster than coal), aarch64 wheel built and tested in an emulated container; no robot timing yet |
| #5 A7 safe test tooling | done | Review findings fixed: hold stop by default, speed caps, stable-pose entry, recomputed clearance for known hits, and cancel retries. Daemon 1.15.1 behaviour checked. Merged into main. |
| #10 S0 early robot demo | in progress (robot) | Runs so far: lonely1 filtered 0.25× completed, min measured clearance 5.1 mm (8 mm planned). dying1 original replayed at operator request (same as before: z −30 mm, roll 33°). dying1 filtered 1× aborted after 76 ticks by the measured-clearance guard (4.1 mm < 5 mm), then hold and slow return to neutral: the real head overshoots the filtered target by ~4 mm at full speed, so a target-only filter is not enough at real speed (S2). irritated2 original played (new candidate from A5): measured pitch 29°, roll ~14–19°, yaw 24°, z up to +19 mm; measured-pose clearance −3.7 mm (rim60) / −0.2 mm (coarse); contact label pending from the operator. Real-robot fixes to the safety tooling are committed and the tests are updated (78 pass). |
| Live operator UI | in use on the robot; recovery fix tested on the fake daemon only | `python -m demo.live_ui --url http://<robot-ip>:8000` ([docs/live_ui.md](live_ui.md)). **Default page simplified** after operator feedback: move list, Original / Filtered / Original then filtered at 1×, pollen-coarse 8 mm, measured abort off (logged only), STOP; plans cached at startup; one connection check; 1 s checked entry floor at 3× the entry peak speeds. Press to move start 4.8–5.3 s → 2.0 s on the fake daemon (not yet timed on the robot). The full page is `--advanced`. Robot fix (15:32 runs: entry refused from a pose against the shell at −0.9 to −6.3 mm, bare TimeoutError on a 100 ms first connection): the simple page now always returns to neutral (after each move, STOP and errors), its gotos use a non-decreasing path rule (≥ min(start, end) − 1 mm) with a back-off along the normal from contact, and it uses a persistent session with 300 ms control timeouts and named timeout errors. The advanced page keeps the strict rules. Plays 25 risky/typical moves with the filter ON (native or Python, computed on Play: 2–250 ms native, 20 ms–5 s Python) or OFF, pollen-coarse/rim60, margin per run, measured-abort threshold and monitor-only mode changeable during a run, 0.25/0.5/1×. Reuses the A7 chain and the S0 player's checks; originals may plan below the margin, known hits unfiltered need explicit acceptance. STOP/Escape, checked slow return to neutral, live clearance plot, per-run JSONL logs in `logs/ui/`, contact labels to `data/labels_live.jsonl`, spoken announcement. First robot use (2026-12-17): dying1 filtered 8 mm 0.25× aborted at 4.9 mm measured (roll overshoot ~2°, body yaw lag ~8° in a fast roll-up; plan ≥ 8.0 mm); the hold was stored at 2.7 mm and the head settled to 0.2 mm on the back shell block, and Return to neutral was blocked by the absolute 5 mm abort. Fixed: recovery moves guard relative to the start clearance (path ≥ start − 0.5 mm, measured ≥ start − 1 mm), a checked back-off along the contact normal offered when a hold reads below the abort threshold, holds logged, errors unwrapped. 18 tests against the fake daemon (103 in the suite). Native rim60 holds `yeah_nod` on 411/422 ticks where Python modifies none (budget), to look at. |
| #3 A5 animation checker | done, merged | branch `a5-checker`: `python -m reachy_collision.check`, report + `--propose-fix` (no faster than the original). Library scan (rim60, 3 mm, retract allowed): 81 OK / 5 near / 21 hit; worst dying1 −42.8 mm, irritated2 −23.6, dance3 −9.4, scared1 −8.3, dance2 −8.2. irritated2 and scared1 are new candidates to verify on the robot. |
| #17 A3b native filter | done, merged | One Rust call per tick, IK/joint limits via Pollen's reachy_mini_rust_kinematics (Apache-2.0) linked in Rust. Parity: 107/107 library moves identical on the same distances; 102–103/107 within 0.1 mm against coal (the 3 retract poses and 3 boundary moves diverge because coal and parry differ by 0.01–0.03 mm near contact and the non-decreasing slack rule flips). Mac median ordinary tick 11 µs coarse / 27 µs rim60 (Python 136 µs). Worst tick bounded by `max_queries` (default 256): 0.55 ms coarse / 1.7 ms rim60 on the Mac, holding on 1.1 % / 5.2 % of ticks. aarch64 wheel built, matches the Mac in an emulated arm64 container. **Next: measure it on the CM4 (A6)**; at ~10× slower than the Mac, the 1 ms budget needs a cap of ~32–64 queries on coarse and rim60 would miss it. |
| head_radius_m fix | done | found by the A3b port: the displacement bound ignored the head piece placement on pollen-coarse (98.7 → 110.8 mm), ~12 % optimistic on rotation; fixed on main |
| E5 report to Pollen | draft done, merged; not filed | `docs/upstream/collision_model_report.md`, reproducible with `geometry/compare_to_pollen.py {head,shell,placement,rest}`. Head hull up to 7.2 mm too small; shell blocks mean gap 4.5 mm, intrusion up to 13.7 mm, crest up to 25 mm low; placement only in a commented-out URDF block; retract poses −4.5 to −5.9 mm. Note: Placo's live check uses 5 boxes/cylinders, not these meshes; MuJoCo uses these meshes. **Open before filing or going public:** licences (Pollen code Apache 2.0, hardware/design files CC BY-SA-NC per their README; this repo has no licence yet; CoACD licence unverified). |
| Deformed tilt cone | closed, ruled out | passes up to ~1,300 of 20,000 held-out poses under the margin; see `results/tilt_cone_v2.txt` |

### Changes since v3

- **Body yaw lag (found live, dying1 filtered at 0.25×):** the body follows its yaw target more slowly than the head follows its own (−13.6° measured vs −21.2° commanded) while the head overshoots roll (30.6° vs 28.9°). Because the shell turns with the body, every planned frame at ≥ 8 mm still came down to 4.9 mm measured. The filter must check clearance with the body yaw the robot will actually have: either limit the commanded body-yaw rate to what the body can follow, or check each frame against a predicted (lagging) body yaw. Measure the lag in S2 (B3).
- **Abort hold:** holding the pose measured ~66 ms after the abort kept the head 2.7 mm from the shell, and it then settled onto it. A hold should not sit deeper than the abort point; prefer the last accepted target, or a checked back-off.

- The candidate default for the filter is **rim-60 + exact head hull** (A1b). Keep Pollen's coarse profile for comparison.
- Try a 3 mm lateral margin with the refined geometry instead of 5 mm: 12/13 labels, all 6 hits caught, and 0.3 mm to spare for fear1. Give the retracted rest region (sleep family and `waiting`) an explicit allowance of about −2 mm. Set both in B1a using S1 hand contacts.
- Use fear1 as the reference case for overshoot in S2. Its commanded targets read the same as downcast1 (7.91 mm), so only the overshoot model can protect it.
- A3b is on the critical path for real-time use. On the Mac the Python filter takes 2.9 ms p99 on ordinary ticks and 35–48 ms on boundary ticks. The native port must cap work per tick and handle 60 pieces and a 2,233-vertex head hull. Simplify the hull within a stated tolerance if needed.
- E5 can start now: report the head-hull and shell-block findings to Pollen and offer the refined pieces as a contribution.
- G6 has more evidence: at `mini-deep-sleep`'s deepest frame, the real meshes clear the front walls by only 0.4 mm. The approach must be gentle to avoid scratching.

## Context

- The daemon (1.15.1, AnalyticalKinematics) clamps only yaw (relative head–body 65°, body 160°). It has no roll/pitch/z envelope and no speed limit. Face tracking and wobble offsets are added daemon-side, after the app's `set_target` and before IK.
- 13 moves were labelled on the robot: 6 hits, 7 no-hits. Contact was lateral, against the shell rim. Combined roll+pitch tilt, shifted by x/y, explains it; yaw alone did not explain these contacts.
- Best candidate so far is the GJK distance between the full head convex hull and the 7 convex shell pieces. On measured poses at a 5 mm margin it gets 12/13 labels and 0.05 % false-unsafe frames against the mesh reference (δ = 0.04 mm). It runs in ~16 µs on a Mac; it has not been measured on the robot.
- Target-side numbers are now checked (A1). The recordings did not capture `target_body_yaw`, and `real_eval.py` used to substitute the measured yaw. It now reconstructs the commanded body yaw from `target_head_joints[0]`. On commanded targets fear1 (a hit) and downcast1 (a no-hit) both read 7.9 mm, and relief1 (a no-hit) 8.7 mm: there is no separation on targets, so fear1 is only caught on measured poses.
- The meshes read negative clearance at rest: −5.9 mm at the SDK sleep pose, −4.8 mm on `waiting`, which is a no-hit. 99 % of `waiting`'s measured frames are below 5 mm.

## Goals

| ID | Goal | Done when |
|---|---|---|
| G1 | Filter that changes motion as little as possible while protecting the shells | Safety slack `s = clearance − regional_margin`. From a safe start, `s ≥ 0` on every output and on the segment to it. From an unsafe start, `s` is non-decreasing until it reaches ≥ 0, with no snap. Every output passes a single acceptance gate (finite FK, joint limits, clearance, segment). Zero missed contacts on the three validation sets below. Motion impact is reported per move and pooled, with targets (not guarantees): < 1 % ticks modified on confirmed no-hit moves, p99 deviation ≤ 3 mm / 3° outside hits, and explicit translation/rotation rate limits respected. Sleep/wake trajectories are validated separately. Poses designed by Pollen to retract the head into the shell (`mini-deep-sleep`, the SDK sleep pose, `waiting`, `toc-toc-toc`) are known-safe: the pose itself must not be blocked. The approach still matters, though, because sliding against the inner edge can scratch the shells. Near the shell, these moves fall under the gentle-contact speed limits (G6) rather than the hard margin. |
| G2 | Cost measured, with a native path | p50/p99/max on the CM4 under daemon load, **per tick class**: ordinary, projecting, penetrating, fallback (including IK/FK and logging). Control-loop jitter and missed deadlines compared with the baseline. Budgets (engineering targets): native check ≤ 100 µs, worst-class filter tick ≤ 1 ms. Language choice justified mainly on packaging. |
| G3 | Before/after on the risky animations, with a demo | Offline report generated from the filter outputs, and a viewer built from that report. Filtered real-robot runs labelled by the operator. Known hits are never replayed unfiltered. |
| G4 | Integration for app developers, with a fix-your-app prompt | CLI move checker, a package and API, a guide, and a prompt validated on one pilot app with the maintainer's agreement. |
| G5 | Integration for Reachy Mini | Daemon patch with off/log/enforce and geometry profiles, run on the robot (log, then enforce), rollback tested, and an upstream issue/PR package. |

### Three validation questions (kept separate)

1. **Static geometry:** hand-recorded contacts plus independent near-contact negatives, on measured poses, split by region and session (not adjacent samples). Answers "is the margin map right?"
2. **Detection on commanded trajectories:** the historical 13 runs plus the motion library, on targets with reconstructed body yaw. Answers "would the filter have caught these?"
3. **Actual filtered runs:** contact-free outcome on the robot. Answers "does it work end-to-end?"

## Enforcement semantics

- **log mode:** pass-through plus logging, and fail-open on errors.
- **enforce mode: fail-safe, never fail-open.** An invalid or late filter output is rejected, and the last validated command is retained. Repeated failures latch the filter and report; recovery is controlled. Activation seeds from the measured state. Exceptions, deadline overruns and stale state are tested.

## Safety rules for physical tests

- Never replay a known hit unfiltered, in any mode (log mode and pilot "before" runs included). The "before" evidence is the 13 existing recordings, plus video.
- Before any session: tracking, wobble and competing motion sources are disabled, and no app holds the robot.
- Abort chain (ticket A7): an independent operator stop that cancels and holds the measured pose by default, a watchdog on stale telemetry, and a retreat path checked before moving (no unconditional goto to neutral). Cutting torque is an explicit escalation and requires supporting the head.
- Hand-guided sessions: support the head, make a gentle first contact, never force it. Restore torque only with the target matched to the present pose, under supervision. Restore the analytical engine before any motion session.
- Amplitude and speed are increased separately and one step at a time.

## Tickets (dependency lists)

🤖 = needs the robot, 👤 = needs the operator present.

| ID | Ticket | Depends on |
|---|---|---|
| **A1** | Core library `reachy_collision/` (signed distance with EPA, witness, normal, frame conversions, pinned geometry). **First task:** fix the body-yaw fallback in `real_eval.py`, reconstruct target body yaw from `target_head_joints[0]`, mark missing data explicitly, and recompute the target-side table. Diff the geometry between 1.15.1 and 1.16.x. Golden tests. | — |
| **A1b** | Refined collision geometry where it matters. The 7 coarse shell blocks fit the real shell poorly near the rim, which is where every contact happens; the lower part is irrelevant. Their placement also comes from a commented-out block of `robot_simple_collision.urdf`. Build a finer convex decomposition (e.g. CoACD) of the visual shell restricted to the rim band, and of the lower part of the head, then re-evaluate the 13 labels, the rest-pose error and the cost. Note on seams: gaps between adjacent convex pieces are accepted. The head is much wider than any seam and is wrapped in a single convex shape, so it can't enter one without touching a neighbouring piece. Seams are reported, but closing them is not a goal. This follows Pollen's own approach: their coarse collision model already splits the shell into separate convex blocks with gaps between them. A1b only refines those blocks where contact happens. | A1 |
| **A5** | Animation checker `reachy-collision-check`, for animators as well as CI. It reports the risky frames of a recorded or procedural move (targets, optional face-tracking anchor and wobble; simulated flags reported separately from observed contacts), and once B exists it **proposes a corrected animation**: filtered, smoothed, and exported in the dataset format so it can be reviewed and re-recorded. | A1 (correction: B) |
| **L1** | Library-wide expressivity study: run each candidate filter over the full emotions and dances libraries (plus speech gestures) and report, per move and per family, ticks modified, deviation, and whether the move still reads the same. Feeds the strategy decision and E4. | A1, B2a |
| **A7** | Safe test tooling: operator stop, cancel-first, telemetry watchdog, checked retreat path, ≥ 50 Hz monitoring with no swallowed exceptions. Dry-run tests. | A1 |
| **A3** | Native distance prototype (Rust, parry3d, PyO3, abi3 aarch64 wheel; or extend `reachy_mini_rust_kinematics`). Distance only, with a bounding-sphere quick accept. | A1 |
| **B2a** | Reference filter prototype (Python): one projection method plus a hold-last-safe fallback, automatic body yaw resolved inside the candidate loop, a single acceptance gate, a segment check on the joint-interpolation path (bounded subdivision or a displacement bound), slack semantics, rate limits, fail-safe enforce semantics. | A1 |
| **S1 🤖👤** | Robot session 1: **A4** hand contacts plus near-contact negatives; A2 Python cost on the CM4. | A7 |
| **B1a** | Static margin map from S1 (validation question 1), rest region handled explicitly. | S1, A1 |
| **S0 🤖👤** | Early visual demo of the GJK filter on the robot (requested by the operator, before calibration). Play prefiltered trajectories of the risky moves through `set_target` with A7's safety chain, using the coarse model and a conservative margin (5 + 3 mm), at 0.25× then 0.5× then 1×. Known hits are never replayed unfiltered. The same before/after is shown side by side in the viewer. This is a smoke test, not calibration. | A1, A7, B2a |
| **G6** | Gentle contact (velocity damper near the shell, tangential limit, per-animation opt-in), first for Pollen's retract poses. | S2 |
| **S2 🤖👤** | Robot session 2: **slow boundary verification** with B1a, then **B3**: overshoot/lag with conservative interior moves, raising amplitude and speed separately. Ends with a validated speed envelope or an explicit operating-speed restriction. | B1a, B2a, A7 |
| **B** | Final margin map and filter (B1 + B2) against validation questions 1 and 2. | S2 |
| **C1** | Offline before/after report (per move and pooled; confirmed no-hits separated from unlabelled stress gestures). | B |
| **C2** | Viewer and demo generated from C1 outputs (static three.js). | C1 |
| **S3 🤖👤** | Robot session 3: **C3** filtered runs (validation question 3). Prefiltered paths are played with competing sources disabled; the joints and yaw actually accepted, timing and skipped ticks are verified. **A6**: native and filter cost per tick class. | B, A7, A3 port |
| **A3b** | Port the chosen filter to native, single call, parity test < 0.1 mm against Python. | B, A3 |
| **D1** | App package and API. The geometry-hash check is specified only once the daemon exposes the hash (else a version check). | B |
| **D2** | Guide plus coding-agent prompt. | D1, A5 |
| **E1** | Daemon patch (hook after tracking and wobble; joint-space paths via FK; off/log/enforce; geometry profiles, default log, enforce opt-in, unknown profile = no enforcement; per-tick timing; tests). | B, A3b |
| **S4 🤖👤** | Robot session 4: **E2** daemon in log then enforce mode with the pilot app; rollback tested first; jitter compared with the baseline. **D3** pilot app before/after (filtered only). | E1, D2, S3, pilot availability |
| **E3** | Upstream issue/PR package. | S4, C1 |
| **E4** | Proposed adjustments to moves that reached the shell on this unit (observed contacts only). | B |
| **E5** | Report the collision-model findings to Pollen: stale hull vs the 1.15.1 head, coarse blocks intruding up to 13.7 mm at the back, and block tops below the real crest at the front-right. Offer the refined pieces as a contribution. Can start now. | A1b |

**Critical path:** A1 → A7 → S1 → B1a → S2 → B → A3b → (S3 ∥ E1) → S4 → E3. **The four robot sessions set the pace.** In parallel: A5, A3 and B2a right after A1; C1/C2, D1/D2 and A3b after B.

## Risks

- Mesh fidelity and unit-to-unit variation: per-region calibration, validation split by region and session, and re-calibration on other units.
- Non-default shells or head accessories: geometry profiles, no enforcement for unknown profiles.
- SDK version skew (apps venv 1.16.0, daemon 1.15.1): geometry diff in A1, version check in D1.
- Daemon changes on a live robot: branch, tested rollback, log mode first, fail-safe enforce semantics.

## Intentional gentle contact

Some animations should come close to the shell, or rest against it, without rubbing or hitting. A hard margin everywhere forbids that. The candidate approach is to treat near-contact as a speed limit rather than a wall. The speed toward the shell is limited in proportion to the remaining clearance (a velocity damper), so the head can only arrive slowly. Tangential speed is limited while within a contact band, so the head doesn't rub. Optionally, motor stiffness is lowered in that band. Contact becomes allowed per animation (an explicit flag), not by default. The first users are Pollen's retract poses (`mini-deep-sleep`, sleep, `waiting`, `toc-toc-toc`). The pose is legitimate, but the head should arrive slowly and not slide along the rim, to avoid scratching the shells. Success criteria: no audible contact, and no visible scratch after repeated cycles. Ticket **G6**: design and evaluate it after S2, since it needs the speed envelope.

## Later

- Two-rate architecture (`docs/future_work.md`).
- Antennas and external obstacles.
