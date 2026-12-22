---
type: Decision Record
title: "DR-0012: SafeShell limits speed, motor control limits force"
description: "A slow contact or a resting head is let through. A strong static press is handled first by motor control, as the safety net; SafeShell is best effort there, to keep moves expressive."
area: architecture
decision_status: accepted
tags: [decision, contact, speed, motors]
generated: { by: pi/claude-opus-5-6, at: 2026-12-22T23:19:55Z }
sources:
  - { id: speed-rule, resource: "https://github.com/cpoisson/reachy-mini-safeshell/issues/44", title: "Let speed decide: allow a slow, gentle contact for any move" }
  - { id: labels, resource: "../operator_session_2026-12-17.md", title: "Operator session of 2026-12-17" }
---

# DR-0012: SafeShell limits speed, motor control limits force

**Decision (owner).** SafeShell prevents impacts and rubbing, so its rule depends on speed. A slow contact and a resting head are let through. A strong static press is handled first by motor control, as the safety net; SafeShell is best effort there and adds no limit on depth or force for it.

**Why.** SafeShell sees positions, not forces. When `waiting` simply rests on the shell, the model (`pollen-fine`) already reads about 6 mm of overlap, so it cannot tell a light press from a strong one.

**What "slow" means in the owner's labels.** Fastest approach of the head while less than 3 mm from the shell, original moves, measured on the robot over 60 ms:

| Move | Owner's label | Speed |
|---|---|---|
| `waiting` | gentle contact, "touches very slowly: acceptable" | 13–14 mm/s |
| `mini-deep-sleep` | gentle contact, "same as waiting" | 13–18 mm/s |
| `lonely1` | contact | 37–50 mm/s |
| `headbanger_combo` | heavy contact | 240–269 mm/s |

No labelled move falls between 18 and 37 mm/s measured, so the exact limit is still a choice.

**Not verified:** whether the daemon or the motors limit a sustained press today. If they do not, nothing known stops a slow, strong press.

**Status.** The rule is not built: SafeShell still lets four moves rest by name. The work is tracked in SafeShell [#44](https://github.com/cpoisson/reachy-mini-safeshell/issues/44).
