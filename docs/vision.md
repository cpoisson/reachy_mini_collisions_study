# Vision

Every animation played on a Reachy Mini should be safe and stay expressive, without its author having to think about it.

Read this before deciding scope, priorities or trade-offs in the study or in the `reachy-mini-safeshell` package. When a choice conflicts with it, the vision wins, or this file changes first.

## The problem

Some animations bang the head against the shell, knock the Stewart rods on the lip of the opening, or scrape the shell on the way down. That wears the shells and spoils the moment: a knock, a jerky stop, an unpleasant feel. In the default configuration tested for this study, the daemon clamps yaw and does not check for shell contact.

## Safe and expressive

- **Safe:** no strong impact and no scraping against the shell. A gentle touch is allowed: Pollen's retract poses rest on the shell by design.
- **Expressive:** keep the amplitude and speed the robot is capable of. Slow approaches to the shell must stay possible, and so must fast moves that are safe.

## For every animation, at every stage

It applies to Pollen's library, community apps and AI-generated animations alike, at three moments:

- **while designing:** early feedback to animators and to the AI tools that generate animations;
- **at publication:** the animation is checked before it's shared;
- **at playback:** a live safety net.

## Where filtering can run

1. **Now, in the app:** the `reachy-mini-safeshell` package and a prompt any developer, or their coding agent, can use to fix an app. An end-to-end test in a real app (santa_factory) checks that path (#48).
2. **Daemon integration — deferred:** the pre-IK hook remains a prototype. See the [no-go decision and criteria for revisiting it](decisions/0010-defer-daemon-integration.md).
3. **Before the motors — not built:** a separate check would be needed for commands that bypass IK.

## What the project delivers

- **A study** that documents the problem, the methods tried and the measurements on the robot (this repository).
- **A clean, reusable package** in its own repository (`cpoisson/reachy-mini-safeshell`).
- **Reproducible experiments,** including a collision-mesh comparison and a simulation-only daemon-hook prototype.

Everything is open source under Apache 2.0, as a community project. What Pollen provides is always kept clearly apart from what this project adds.

## Guiding principle

Change the motion as little as possible. Predict where the robot will really be, lag included, correct only what's needed, and fit within the robot's compute budget.
