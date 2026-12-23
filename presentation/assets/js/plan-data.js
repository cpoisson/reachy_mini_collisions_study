// Roadmap data, transcribed from docs/plan.md (v3). Edit this file to update the plan slides:
// goals, tickets (with their dependency lists), critical path, robot sessions, safety rules.
// The dependency graph is drawn from `tickets[].deps` only.

export const PLAN_VERSION = "docs/plan.md v3, superseded by v4";

export const goals = [
  {
    id: "G1", goal: "A filter that protects the shell and changes the motion as little as possible",
    done: [
      "Safety slack s = gap − regional margin. From a safe start, s ≥ 0 on every output and on the segment that goes to it. From an unsafe start, s never decreases until it gets to 0, with no sudden step.",
      "Every output passes one acceptance gate: finite FK, joint limits, clearance, segment.",
      "The filter finds all contacts in the three validation sets.",
      "A report of the motion change per move and for all moves, against targets (not guarantees): less than 1 % of ticks changed on confirmed no-hit moves, p99 deviation ≤ 3 mm / 3° outside hits, translation and rotation rate limits kept. Separate validation of the sleep and wake trajectories.",
    ],
  },
  {
    id: "G2", goal: "Cost measured on the robot, with a native path",
    done: [
      "p50 / p99 / max on the CM4 with daemon load, per tick class: ordinary, projecting, penetrating, fallback (IK/FK and logging included).",
      "Control-loop jitter and missed deadlines, compared with the baseline.",
      "Budgets, which are engineering targets and not measurements: native check ≤ 100 µs, worst-class filter tick ≤ 1 ms. Packaging is the main reason for the language choice.",
    ],
  },
  {
    id: "G3", goal: "Before/after on the risky moves, with a demo",
    done: [
      "An offline report made from the filter outputs, and a viewer made from that report.",
      "Filtered runs on the robot, with labels from the operator. Never replay a known hit with no filter.",
    ],
  },
  {
    id: "G4", goal: "Integration for app developers, with a fix-your-app prompt",
    done: ["A CLI move checker, a package and API, a guide, and a prompt validated on one pilot app, with the agreement of its maintainer."],
  },
  {
    id: "G5", goal: "Integration in Reachy Mini",
    done: ["A daemon patch with off/log/enforce modes and geometry profiles, run on the robot (log, then enforce), with a tested rollback and an upstream issue/PR package."],
  },
];

export const validationQuestions = [
  ["Static geometry", "Contacts recorded by hand, and independent near-contact negatives, on measured poses, split by region and by session.", "Is the margin map correct?"],
  ["Detection on commanded trajectories", "The 13 historical runs and the motion library, on targets with a body yaw calculated again.", "Would the filter find these contacts?"],
  ["Filtered runs on the robot", "No contact on the robot.", "Does it work end to end?"],
];

export const tickets = [
  { id: "A1", status: "done", title: "Core library", deps: [], text: "reachy_collision/: signed distance (EPA), nearest points, normal, frame conversions, pinned geometry. First task: correct the body-yaw fallback in experiments/01_envelopes/real_eval.py, calculate the target body yaw again from target_head_joints[0], mark missing data, calculate the target table again. Diff the geometry between 1.15.1 and 1.16.x. Golden tests." },
  { id: "A5", status: "done", title: "Animation checker", deps: ["A1"], text: "reachy-collision-check, for animators and CI. It gives the risky frames of a recorded or procedural move (targets; optional tracking anchor and wobble; simulated flags kept apart from observed contacts). When B exists, it proposes a corrected move: filtered, smoothed and exported in the dataset format, to review and record again. The correction depends on B." },
  { id: "L1", status: "done", title: "Library expressivity study", deps: ["A1", "B2a"], text: "Run each candidate filter on the full emotions and dances libraries (and the speech gestures). Per move and per family, give the ticks changed, the deviation, and if the move still looks the same. Input for the strategy decision and E4." },
  { id: "A7", status: "done", title: "Safe test tooling", deps: ["A1"], text: "Operator stop, cancel first, telemetry watchdog, checked retreat path, ≥ 50 Hz monitoring with no hidden exceptions. Dry-run tests." },
  { id: "A3", status: "done", title: "Native prototype", deps: ["A1"], text: "Rust, parry3d, PyO3, abi3 aarch64 wheel; or an extension of reachy_mini_rust_kinematics. Distance only, with a quick accept from a bounding sphere." },
  { id: "B2a", status: "done", title: "Reference filter (Python)", deps: ["A1"], text: "One projection method and a hold-last-safe fallback, automatic body yaw resolved in the candidate loop, one acceptance gate, a segment check on the joint-interpolation path, slack semantics, rate limits, fail-safe enforce semantics." },
  { id: "S1", status: "partly", title: "Robot session 1", session: true, deps: ["A7"], text: "A4: hand-guided contacts and near-contact negatives. A2: Python cost on the CM4." },
  { id: "B1a", status: "replaced", title: "Static margin map", deps: ["S1", "A1"], text: "From S1 (validation question 1), with a specified rule for the rest region." },
  { id: "S2", status: "done", title: "Robot session 2", session: true, deps: ["B1a", "B2a", "A7"], text: "Slow check of the boundary with B1a, then B3: overshoot and lag with cautious moves inside the boundary. Increase amplitude and speed separately. The result is a validated speed envelope or a specified speed limit." },
  { id: "B", status: "partly", title: "Final margins + filter", deps: ["S2"], text: "B1 + B2, checked against validation questions 1 and 2." },
  { id: "G6", status: "done", title: "Gentle contact", deps: ["S2"], text: "Intentional gentle contact: velocity damper toward the shell, tangential speed limit in a contact band, optional lower stiffness, opt-in per move. Designed and evaluated after S2, because it needs the speed envelope." },
  { id: "C1", status: "done", title: "Before/after report", deps: ["B"], text: "Per move and for all moves; confirmed no-hits kept apart from stress gestures with no label." },
  { id: "C2", status: "done", title: "Viewer and demo", deps: ["C1"], text: "Made from the C1 outputs (static three.js)." },
  { id: "A3b", status: "done", title: "Native filter port", deps: ["B", "A3"], text: "Single call, parity test < 0.1 mm against Python." },
  { id: "S3", status: "done", title: "Robot session 3", session: true, deps: ["B", "A7", "A3b"], text: "C3: filtered runs (validation question 3). Play prefiltered paths with the other motion sources off. Check the joints and yaw really accepted, the timing and the skipped ticks. A6: native and filter cost per tick class." },
  { id: "D1", status: "done", title: "App package + API", deps: ["B"], text: "Specify the geometry-hash check only when the daemon gives the hash. If not, a version check." },
  { id: "D2", status: "partly", title: "Guide + agent prompt", deps: ["D1", "A5"], text: "" },
  { id: "E1", status: "partly", title: "Daemon patch", deps: ["B", "A3b"], text: "Hook after tracking and wobble; joint-space paths through FK; off/log/enforce; geometry profiles (default log, enforce as an option, no enforcement for an unknown profile); timing per tick; tests." },
  { id: "S4", status: "open", title: "Robot session 4", session: true, deps: ["E1", "D2", "S3", "ext:pilot"], text: "E2: daemon in log, then enforce mode, with the pilot app; rollback tested first; jitter compared with the baseline. D3: pilot app before/after (filtered only)." },
  { id: "E3", status: "open", title: "Upstream issue/PR", deps: ["S4", "C1"], text: "" },
  { id: "E4", status: "partly", title: "Move adjustments", deps: ["B"], text: "Proposed changes to moves that touched the shell on this unit (observed contacts only)." },
];

// status: done | partly | open | replaced (as of 2026-12-18; see docs/plan.md Status)
export const external = { "ext:pilot": "pilot app available" };

// docs/plan.md v3: A1 → A7 → S1 → B1a → S2 → B → A3b → (S3 ∥ E1) → S4 → E3
export const criticalPath = ["A1", "A7", "S1", "B1a", "S2", "B", "A3b", "S3", "S4", "E3"];
export const parallelOnPath = { E1: "S3" }; // E1 runs alongside S3 on the critical path

export const sessions = [
  { id: "S1", what: "A4 hand-guided contacts and near-contact negatives; A2 Python cost on the CM4", needs: "A7" },
  { id: "S2", what: "Slow check of the boundary (B1a), then B3 overshoot and lag; amplitude and speed increased separately", needs: "B1a, B2a, A7" },
  { id: "S3", what: "C3 filtered runs (validation question 3); A6 native and filter cost per tick class", needs: "B, A7, A3b" },
  { id: "S4", what: "E2 daemon in log then enforce mode with the pilot app, rollback tested first; D3 pilot app before/after (filtered only)", needs: "E1, D2, S3, pilot app" },
];

export const safetyRules = [
  "Never replay a known hit with no filter, in any mode, also in log mode and in the before runs of the pilot. The before evidence is the 13 existing recordings, and video.",
  "Before a session, turn off tracking, wobble and other motion sources. Make sure that no app controls the robot.",
  "Abort chain (ticket A7): an independent operator stop that puts the motors in a safe mode, first a cancel of active moves, a watchdog on old telemetry, and a retreat path that gets a check before it moves. No unconditional goto to neutral.",
  "Hand-guided sessions: hold the head, make a gentle first contact, never push it. Turn the torque on again only when the target is equal to the present pose, with supervision. Set the analytical engine again before a motion session.",
  "Increase amplitude and speed separately, one step at a time.",
];

export const enforcement = [
  ["off", "No filtering."],
  ["log", "The pose goes through, with logs. Fails open on errors."],
  ["enforce", "Fails safe, never open. The filter rejects an invalid or late output and keeps the last validated command. Repeated failures latch the filter, and it reports the latch. Recovery is controlled. Activation starts from the measured state. Tests cover exceptions, deadline overruns and stale state."],
];
