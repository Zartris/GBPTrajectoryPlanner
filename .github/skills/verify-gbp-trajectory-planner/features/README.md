# GBP Trajectory Planner verification map

Read this index before driving the app. Then follow the matching feature file as the maintained source of truth.

## Baseline preconditions

- Work from the repository root.
- Build and launch an owned stack with `scripts/verify_web_stack.py launch`.
- Drive all current features with one `drive-features` invocation.
- Use `config/scenarios/merge.toml` unless a feature explicitly names another scenario.
- Require doctor success before a journey.
- Use a unique `--port` and `RUN_DIR`; never share or double-drive another run.

## Driving conventions

- Treat `/ws` on the simulator as the production transport between the browser viewer and simulator.
- Drive pause/resume with the exact JSON commands in the feature map, not an internal flag.
- Stable visual handles are `data-testid` values in `web-viewer/src/App.tsx`.
- Preserve pre-action and post-action state in evidence.
- Record every reachable entry point separately; one journey through the shared transport does not verify a different UI entry point.

## Proof and skip reporting

- WebSocket proof contains outgoing commands plus independent raw serialized `RobotStateMsg` observations.
- Render proof contains `viewer-live.png`, `viewer-paused.png`, the viewer log, `all-features.json`, and robot telemetry from the same run.
- Pause proof observes absence of raw state broadcasts during pause, then changed 3D position after resume.
- Collision proof requires a positive `ir_factor_count` and sampled distance, not just a route description.
- Report an unmet map precondition as a failure and document the reason in the feature's `Gotchas`.

## Feature entry contract

Every file has four H2 sections in order: `Sub-features`, `How to get to it (user POV)`, `Driving it with verify-stack`, and `Gotchas`.

## Features

- [Live fleet telemetry](./live-fleet-telemetry.md) — connect, identify robots, and observe motion in the browser viewer.
- [Pause and resume](./pause-resume.md) — stop and restart the live fleet from the browser toolbar.
- [Merge collision avoidance](./merge-collision-avoidance.md) — observe GBP inter-robot factors during convergence.
- [Camera navigation](./camera-navigation.md) — orbit, pan, follow a robot, and reset the view.
- [Visual layers](./visual-layers.md) — show or hide scene and debugging layers.
