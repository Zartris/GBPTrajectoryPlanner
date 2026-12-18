# GBP Trajectory Planner verification map

Read this index before driving the app. Then follow the matching feature file as the maintained source of truth.

## Baseline preconditions

- Work from the repository root.
- Build and launch an owned stack with `scripts/verify_stack.py launch`.
- Use `config/scenarios/merge.toml` unless a feature explicitly names another scenario.
- Require doctor success before a journey.
- Use a unique `--port` and `RUN_DIR`; never share or double-drive another run.

## Driving conventions

- Treat `/ws` on the simulator as the production transport between the visualiser and simulator.
- Drive pause/resume with the exact JSON commands in the feature map, not an internal flag.
- Stable visual handles are the labels in `src/bins/visualiser/src/ui.rs` and the keys/log strings in `src/bins/visualiser/src/camera.rs`.
- Preserve pre-action and post-action state in evidence.
- Record every reachable entry point separately; one journey through the shared transport does not verify a different UI entry point.

## Proof and skip reporting

- WebSocket proof contains real serialized `RobotStateMsg` values.
- Render proof contains `visualiser.png`, the visualiser log, and robot telemetry from the same run.
- Pause proof observes absence of broadcasts during pause, then movement after resume.
- Collision proof requires a positive `ir_factor_count` and sampled distance, not just a route description.
- Report an unmet map precondition as a failure and document the reason in the feature's `Gotchas`.

## Feature entry contract

Every file has four H2 sections in order: `Sub-features`, `How to get to it (user POV)`, `Driving it with verify-stack`, and `Gotchas`.

## Features

- [Live fleet telemetry](./live-fleet-telemetry.md) — connect, identify robots, and observe motion in the visualiser.
- [Pause and resume](./pause-resume.md) — stop and restart the live fleet from the Control panel.
- [Merge collision avoidance](./merge-collision-avoidance.md) — observe GBP inter-robot factors during convergence.
- [Camera navigation](./camera-navigation.md) — orbit, pan, follow a robot, and reset the view.
- [Visual layers](./visual-layers.md) — show or hide scene and debugging layers.
