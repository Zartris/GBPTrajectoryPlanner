---
name: verify-gbp-trajectory-planner
description: Verify the GBP Trajectory Planner simulator and browser viewer through the production WebSocket protocol, rendered browser, logs, and observable robot state.
user-invocable: true
---

Verify `GBP Trajectory Planner` from the repository root. The primary surface is the browser viewer connected to the simulator at `/ws`. The simulator, bridge, CLI builds, and Rust tests are secondary surfaces.

Use an owned, isolated run directory for every verification:

`RUN_DIR=.github/skills/verify-gbp-trajectory-planner/artifacts/<run-id>`

Treat `.github/skills/verify-gbp-trajectory-planner/features/README.md` as the index. Read the selected feature file before driving it. Do not claim unvisited entry points.

## Launch

Build once and launch both real processes with:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_web_stack.py launch \
  --run-dir "$RUN_DIR" \
  --scenario config/scenarios/merge.toml \
  --port 3107 \
  --web-port 4107
```

`launch` builds the simulator and browser viewer, starts `target/debug/simulator`, and serves the production web build with Vite preview. It uses one simulator port and one browser port. Both processes run in owned process groups.

Ready means all of these are true:

- the helper saved `simulator.pid` and `viewer.pid`;
- `simulator.log` contains `WebSocket server listening`;
- `/`, `/api/status`, and `/api/map` respond from the viewer port;
- `doctor` sees both owned processes and the merge scenario metadata.

The viewer connects to the simulator through the Vite `/ws` proxy. Use unique ports and run directories. Never drive a process whose PID was not recorded by this run.

## Doctor

Run this read-only check before driving:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_web_stack.py doctor \
  --run-dir "$RUN_DIR"
```

Doctor fails unless every recorded PID belongs to the expected command line, the simulator is listening, and the viewer API returns the merge scenario, nodes, edges, and two expected robots.

## Drive

Run every mapped feature on one browser session:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_web_stack.py drive-features \
  --run-dir "$RUN_DIR"
```

This opens the real browser viewer with Playwright. It verifies live robot identification and motion, active inter-robot factors, pause and resume, rendered deltas for every layer, and camera presets, orbit, pan, follow, and reset. It keeps one browser and one production simulator session for the full drive. `drive-pause-resume` remains as a compatibility alias for the same complete feature pass.

For a journey not represented by the helper, use the exact observable recipe in its feature file. Production WebSocket is the stable service handle. Stable browser handles use the documented `data-testid` values in `web-viewer/src/App.tsx`.

## Evidence

Persist proof under the owned run directory:

- `build.log`: real build exit path;
- `launch.json`: command paths, scenario, port, repository revision, and PIDs;
- `doctor.json`: process, API, and scenario checks;
- `simulator.log`: scenario, robot, collision-monitor, pause, and resume observations;
- `viewer.log`: Vite preview output;
- `viewer-live.png`: rendered browser view with the map and two robots;
- `viewer-paused.png`: rendered browser view during the raw quiet window;
- `viewer-resumed.png`: rendered browser view after resume;
- `all-features.json`: per-feature actions, render hashes, telemetry, WebSocket frames, and browser errors;
- `drive-pause-resume.json`: the same complete journey retained under the compatibility action name;
- `layers/`: canvas screenshots for each enabled and disabled layer;
- `camera/`: canvas screenshots for each camera action.

Proof must include the action and resulting state. For telemetry, retain sampled messages rather than only log text. For mutations, independently observe the changed stream. A paused stream must stop producing `RobotStateMsg`; resumed state must change the robot's 3D position. Do not substitute unit tests or internal setters for the production journey. If a feature cannot satisfy its precondition, record the attempted command and unmet condition in that feature's `Gotchas`; do not relabel another entry point as success.

## Cleanup

Always run:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_web_stack.py cleanup \
  --run-dir "$RUN_DIR"
```

Cleanup validates each stored PID and command line before sending a termination signal to that process group. It removes only PID files and leaves logs, JSON, and screenshots. After cleanup, confirm that `cleanup.json` says both process groups stopped and all proof files still exist.

## Helpers

`scripts/verify_web_stack.py` is the maintained harness. It uses Python's standard library around the real simulator and the skill-owned `scripts/verify_all_features.mjs` browser driver. Each run uses its own ports and evidence directory.

To record an annotated demonstration after `doctor`, run:

```bash
rtk npm --prefix web-viewer run record:verification -- \
  --url "$VIEWER_URL" \
  --output "$RUN_DIR"
```

The recorder produces `gbp-viewer-verification.mp4`, a WebM fallback, a final poster, and `recorded-journey.json`.

For ongoing coverage and maintenance, use `/maintain-verification-skill`.
