---
name: verify-gbp-trajectory-planner
description: Verify the GBP Trajectory Planner simulator and Bevy visualiser through the production WebSocket protocol, rendered window, logs, and observable robot state.
user-invocable: true
---

Verify `GBP Trajectory Planner` from the repository root. The primary surface is the Bevy `visualiser` window (`◈ Control`, robot panels, and camera controls) connected to the `simulator` at `/ws`; the simulator, bridge, CLI builds, and Rust tests are secondary surfaces.

Use an owned, isolated run directory for every verification:

`RUN_DIR=.github/skills/verify-gbp-trajectory-planner/artifacts/<run-id>`

Treat `.github/skills/verify-gbp-trajectory-planner/features/README.md` as the index. Read the selected feature file before driving it and do not claim unvisited entry points.

## Launch

Build once and launch both real processes with:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_stack.py launch \
  --run-dir "$RUN_DIR" \
  --scenario config/scenarios/merge.toml \
  --port 3107
```

`launch` runs `cargo build -p simulator -p visualiser`, starts `target/debug/simulator` with `config/config.toml`, and creates a run-scoped config that enables the existing debug-monitor and startup-screenshot addons. When the environment already provides a display, it also starts `target/debug/visualiser`; otherwise it records an explicit `service-only production WebSocket run` in `launch.json` and `doctor.json`. The only changed runtime settings are those addon fields and the screenshot path.

Ready means all of these are true:

- the helper has saved `simulator.pid`, plus `visualiser.pid` when a display exists;
- `simulator.log` contains `WebSocket server listening`;
- a rendered run has `connected to simulator` in `visualiser.log` and a non-empty `visualiser.png`; a service-only run explicitly records that the visualiser was not started;
- `doctor` receives `RobotStateMsg` JSON for the scenario's robots.

The simulator broadcasts on the bind from `--bind` (`src/bins/simulator/src/main.rs`). The visualiser reads `WS_URL`, `MAP_PATH`, and `CONFIG_PATH` (`src/bins/visualiser/src/main.rs`). Use unique ports and run directories; never drive a process whose PID was not recorded by this run.

## Doctor

Run this read-only check before driving:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_stack.py doctor \
  --run-dir "$RUN_DIR"
```

The doctor fails unless every recorded PID still belongs to its expected command line, the WebSocket returns simulated robot state, and the two merge-scenario robot IDs are present. Rendered runs additionally require the visualiser connection and PNG. The result is saved as `doctor.json`. A service-only result is a disclosed stand-in for desktop rendering: it does not prove window input, camera behavior, screenshots, or draw-layer behavior.

## Drive

Run the mapped journey:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_stack.py drive-pause-resume \
  --run-dir "$RUN_DIR"
```

This sends `{"command":"pause"}` and `{"command":"resume"}` over the same `/ws` production protocol that the `⏸ Pause` / `▶ Resume` button queues in `src/bins/visualiser/src/ui.rs`. It records real `RobotStateMsg` before pause, observes that broadcasts stop, and proves movement resumes.

For a journey not represented by a helper, use the exact observable recipe in its feature file. Production WebSocket is the stable service handle; `robot_id`, `position_s`, `current_edge`, `velocity`, `pos_3d`, `ir_factor_count`, and `min_neighbour_dist_3d` are the stable payload fields from `crates/gbp-comms/src/lib.rs`. Visual controls are the labeled strings in `src/bins/visualiser/src/ui.rs`: `⏸ Pause`, `▶ Resume`, `Draw Layers`, `Addons`, `Performance`, and `◈ Robot <id>`. Camera keys and their log evidence are defined in `src/bins/visualiser/src/camera.rs`.

## Evidence

Persist proof under the owned run directory:

- `build.log`: real build exit path;
- `launch.json`: command paths, scenario, port, repository revision, and PIDs;
- `doctor.json`: process, WebSocket, message, and render checks;
- `simulator.log`: scenario, robot, collision-monitor, pause, and resume observations;
- `visualiser.log`: renderer, WebSocket, addon, camera, and robot-state observations;
- `visualiser.png`: rendered Bevy window;
- `drive-pause-resume.json`: action, pre-pause state, quiet window, and resumed state.

Proof must include the action and resulting state. For telemetry, retain sampled messages rather than only log text. For mutations, independently observe the changed stream. A paused stream must stop producing `RobotStateMsg`; resumed state must show a changed `position_s`. Do not substitute unit tests or internal setters for the production journey. If a feature cannot satisfy its precondition, record the attempted command and unmet condition in that feature's `Gotchas`; do not relabel another entry point as success.

## Cleanup

Always run:

```bash
rtk python3 .github/skills/verify-gbp-trajectory-planner/scripts/verify_stack.py cleanup \
  --run-dir "$RUN_DIR"
```

Cleanup validates the stored PID and owning command line before sending a termination signal to that process group. It removes only PID scratch files and leaves all proof artifacts, including logs, JSON, config, and PNG. After cleanup, confirm `cleanup.json` exists and says both process groups stopped; the proof files must still exist.

## Helpers

`scripts/verify_stack.py` is the harness; it is executable and all invocations are shown above. It uses only Python's standard library. It creates no shared seed data because the simulator is scenario-driven, and each run uses its own port and evidence directory.

For ongoing coverage and maintenance, use `/maintain-verification-skill`.
