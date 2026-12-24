# Experiment artifacts

This index records the geometry report and daemon-hook prototype, along with related items from the original study plan. No upstream submission is planned at this stage. Plan references are in [`../plan.md`](../plan.md).

| ID | Item | Status | Depends on | Artifact |
|---|---|---|---|---|
| E5 | Report on the coarse collision meshes (head hull and shell blocks vs the 1.15.1 visual meshes) | Measurements recorded. The coarse meshes affect only the MuJoCo simulation, not the robot | A1b (done) | [`collision_model_report.md`](collision_model_report.md) |
| E1 | Daemon pose-filter hook (position (b): after tracking and wobble, before IK), off by default | Prototype tested in mockup simulation only (1.15.1 and 1.16.0) | B, A3b | [`experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch`](../../experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch), [`../daemon_integration.md`](../daemon_integration.md) |
| E3 | Upstream issue/PR package | Deferred | S4, C1 | none yet |
| E4 | Proposed adjustments to moves that reached the shell on this unit (observed contacts only) | Not started | B | none yet |

Rules for everything in this folder: findings are observations on one robot unit with a reproduction command from this repository, Pollen's existing work is credited, and nothing is filed or pushed without the owner's approval.
