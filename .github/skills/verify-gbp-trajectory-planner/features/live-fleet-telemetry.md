# Live fleet telemetry

Live fleet telemetry connects the visualiser to the simulator and turns each incoming robot message into a rendered robot and a `◈ Robot <id>` status panel.

## Sub-features

- `telemetry-connect` establishes the production WebSocket connection.
- `telemetry-identify` shows both merge-scenario robots.
- `telemetry-motion` shows changing position and velocity over time.

## How to get to it (user POV)

- Start the simulator with the merge scenario, then open the visualiser.
- Inspect the `◈ Control` panel for `2 robots connected`.
- Inspect the `◈ Robot 0` and `◈ Robot 1` panels.

## Driving it with verify-stack

Preconditions:

- `launch` used `config/scenarios/merge.toml`.
- `doctor` succeeded.

- **Connect.** Launch the owned stack. `visualiser.log` contains `connected to simulator`, and `simulator.log` contains `visualiser connected`.
- **Identify.** Run `doctor`. `doctor.json` contains robot IDs `0` and `1`, each with `source` equal to `Simulated`.
- **Observe motion.** Run `drive-pause-resume`; its `before` samples must show a moving robot position and the `resumed` sample must advance after the command. Preserve `visualiser.png` as rendered evidence.
- **Proof.** The same run has `doctor.json`, `visualiser.log`, sampled messages in `drive-pause-resume.json`, and a non-empty screenshot.

## Gotchas

- A listening TCP port is not usable readiness; doctor requires robot JSON and the visualiser render.
- The visualiser may reconnect if the simulator starts later. Trust `connected to simulator`, not the first `connecting to` line.
- `source` in the production JSON distinguishes this simulator journey from the hardware bridge path.
