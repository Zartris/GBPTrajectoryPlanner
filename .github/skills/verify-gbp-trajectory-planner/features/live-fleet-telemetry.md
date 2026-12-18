# Live fleet telemetry

Live fleet telemetry connects the browser viewer to the simulator and turns each incoming robot message into a rendered robot and roster row.

## Sub-features

- `telemetry-connect` establishes the production WebSocket connection.
- `telemetry-identify` shows both merge-scenario robots.
- `telemetry-motion` shows changing position and velocity over time.

## How to get to it (user POV)

- Start the verified stack with the merge scenario, then open the viewer URL from `launch.json`.
- Read `robot-select-0` and `robot-select-1`.
- Select either robot to open its inspector.

## Driving it with verify-stack

Preconditions:

- `launch` used `config/scenarios/merge.toml`.
- `doctor` succeeded.

- **Connect.** Launch the owned stack. `simulator.log` contains `viewer connected`.
- **Identify.** Run `doctor`. It reports the merge scenario and two robots.
- **Observe motion.** Run `drive-pause-resume`. Its `before` snapshot and `resumed` snapshot must contain different robot positions.
- **Proof.** The same run has `doctor.json`, `viewer.log`, `browser-journey.json`, and a non-empty `viewer.png`.

## Gotchas

- A listening TCP port is not usable readiness. Browser proof requires two robot states in the same rendered run.
- The viewer can reconnect after a late simulator start. Use `connection-health`, not an initial connection line.
- `source` in the production JSON distinguishes this simulator journey from the hardware bridge path.
