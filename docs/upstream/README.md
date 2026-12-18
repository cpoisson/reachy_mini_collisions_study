# Upstream items

Items we plan to send to Pollen Robotics (pollen-robotics/reachy_mini). Nothing here has been filed yet. Plan references are in [`../plan.md`](../plan.md).

| ID | Item | Status | Depends on | Draft |
|---|---|---|---|---|
| E5 | Report on the coarse collision meshes (head hull and shell blocks vs the 1.15.1 visual meshes) and an offer of the refined rim pieces | Draft written, not filed. Needs review, a licence file for this repository, and the head hull exported as an STL | A1b (done) | [`collision_model_report.md`](collision_model_report.md) |
| E1 | Daemon pose-filter hook (position (b): after tracking and wobble, before IK), off by default | Prototype run in mockup simulation (1.15.1 and 1.16.0), not filed | B, A3b | [`experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch`](../../experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch), [`../daemon_integration.md`](../daemon_integration.md) |
| E3 | Upstream issue/PR package | Not started | S4, C1 | none yet |
| E4 | Proposed adjustments to moves that reached the shell on this unit (observed contacts only) | Not started | B | none yet |

Rules for everything in this folder: findings are observations on one robot unit with a reproduction command from this repository, Pollen's existing work is credited, and nothing is filed or pushed without the owner's approval.
