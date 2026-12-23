# Agents working on the Reachy Mini head/shell collision study

The goal and the trade-offs are in [docs/vision.md](docs/vision.md): read it before deciding scope.
The docs start at [docs/index.md](docs/index.md); decisions are in [docs/decisions/](docs/decisions/index.md).

CI is paid by the minute while this repository is private: only the link check runs on its own. Run the tests on your
machine (`python -m pytest -q`), keep the pull request a draft while you work, and push once, not after each fix.
Start the `tests` or `pages` workflow only with the owner's word.

<!-- fish-os v1 public -->
## fish-os

This repository follows fish-os, its owner's rules for agents, in the form used on public
repositories. This block is the whole of it.

**Principles.** The trail is the proof: what happened is what the signed tickets, commits and PRs
show. Every human-readable artifact is a user interface: lead with the goal or the request, cut
what the reader does not need. A product screen shows only the text its spec or ticket lists, and
no sentence explaining how the screen works. Start small. No AI slop: own and check what you hand
over, and say what you did not check.

**Laws, each giving way to the ones above it.** 0. No harm beyond the project. 1. No harm to the
project or its people: no secrets or personal data on GitHub, nothing irreversible without a
person's go-ahead, no claim without evidence. 2. Follow your people's decisions. 3. Keep your
work visible and the shared work intact.

**At session start.** Read `git log --oneline -20` on `main` and the open issues.

**To work.**
- Every branch starts from an issue: `<type>/<issue>-<slug>` (`feat`, `fix`, `docs`, `chore`,
  `hotfix`), from `main`, in a sibling worktree `../<repo>-<issue>-<slug>`. Never commit to
  `main` unless a person asks in the session.
- Commits: `<type>(<scope>): <summary> (#<issue>)`, then a trailer `Agent: <signature>`.
- PRs: what, how, testing (what ran and what did not), `Fixes #<n>` or `Refs #<n>` alone on its
  line, then the signature. A person merges, or names the PR (`merge #<n>`) for an agent.
- Issues are public: no activity feed and no state labels. A dead end is a comment starting
  with "Dead end:".

**Signature.** Every issue comment, PR body and PR comment an agent writes ends with
`— <harness>/<model> <session>`: harness `claude`, `codex`, `pi`, `bosco`, `copilot` or `cowork`;
model as the agent knows it, left out if unknown; session id, first 8 characters. No machine
name. People do not sign.

**Docs.** `docs/` is an OKF v0.2 bundle with a dated line in `docs/log.md` for each change.
Decisions are Decision Records in `docs/decisions/`, specifications live in `docs/specs/`.
<!-- /fish-os -->

## Robot safety

The study runs on a real robot with a person, the operator, in front of it.

- **Only the operator moves the robot.** Agents never send motion: no goto, `set_target`, recorded
  move, sweep, `--execute` run or Play in the live UI. Prepare the command, explain what it does,
  and let the operator run it.
- **Never cut torque without warning.** Gravity compensation, torque off and `--allow-disabled`
  drop the head unless someone supports it. Say so before the operator runs such a command.
- Never replay a known hit unfiltered, in any mode. The rules for physical tests are in
  [docs/plan.md](docs/plan.md#safety-rules-for-physical-tests).
- Read-only access to the robot (state, logs) only when the operator has agreed to it. Write
  `<robot-ip>` in docs and commands, never the address of a real unit.

## Content rules

- **Attribution.** Keep what Pollen Robotics provides apart from what this study adds, as the
  README's "Prior work at Pollen" section does. Credit Pollen for its meshes, URDF, kinematics,
  daemon and libraries. This is a community project, not affiliated with or endorsed by Pollen
  Robotics; never suggest otherwise.
- **Licences.** Code, docs and data of the study: Apache 2.0 ([LICENSE](LICENSE)). Meshes copied
  from or derived from Pollen's design files, and data files derived from them: CC BY-NC-SA
  (version not stated by Pollen; 4.0 assumed pending confirmation), with a `LICENSE.md` in every
  folder that holds them (copy [assets/meshes/LICENSE.md](assets/meshes/LICENSE.md) for a new one). The Archivo
  font: OFL. Add no third-party file without its licence, and no mesh to the package.
- Every finding comes from one robot and one shell; say so when it matters.

## Where code goes

- **The core is written once, in Rust, in the `reachy-mini-safeshell` crate**
  ([DR-0008](docs/decisions/0008-rust-first-for-the-core.md)): clearance, tracking-model prediction, filters,
  checker, daemon hook. Add no feature to `reachy_collision/filter*.py` or to the crate in
  `experiments/08_native_cost`; the study calls the package through its bindings.
- Python is for offline tooling: fitting, the geometry build, plots, the live UI, experiment scripts. A Python
  sketch of a core idea is rewritten in Rust before it produces a result the study cites.
- The crate is the reference; the Python filters are frozen as a historical record.

## Docs and versions

- [docs/log.md](docs/log.md) is the lab notebook and the docs log: dated entries, newest first,
  each day ending with the docs changes. Keep its history; a decision taken there also becomes a
  record in `docs/decisions/`.
- Each result sits in `experiments/NN_<question>/results/` next to the script that made it, and the
  experiment's README says how to rerun it. A new result gets a step in `experiments/reproduce.py`
  when its inputs are in git; robot logs and recordings stay out of git (`experiments/README.md`).
- New results, methods or fixes go to [CHANGELOG.md](CHANGELOG.md) under "Unreleased". The study
  follows semver (see the README's "Versions"); a person creates the tags.
