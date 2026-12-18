# Pause and resume

Pause and resume controls stop the simulator's robot tasks and then return them to motion without restarting the visualiser.

## Sub-features

- `pause` queues `{"command":"pause"}` and stops robot-state broadcasts.
- `resume` queues `{"command":"resume"}` and restarts advancing robot state.
- `pause-control` is exposed by the `◈ Control` panel button.

## How to get to it (user POV)

- Choose `⏸ Pause` in the `◈ Control` panel.
- Choose `▶ Resume` after the button changes state.

## Driving it with verify-stack

Preconditions:

- `doctor` succeeded with moving telemetry.
- The selected robot has more route remaining than its current `position_s`.

- **Capture motion.** Run `verify_stack.py drive-pause-resume --run-dir "$RUN_DIR"`. The `before` array contains at least two real `RobotStateMsg` samples.
- **Pause.** The helper sends `{"command":"pause"}` through the production `/ws` endpoint. `simulator.log` contains `simulation PAUSED`, and `drive-pause-resume.json` records a quiet window with no robot-state messages.
- **Resume.** The helper sends `{"command":"resume"}`. `simulator.log` contains `simulation RESUMED`, and the `resumed` sample has a larger `position_s` than the last sampled before pause.
- **Proof.** Confirm the action fields, both pause/resume log lines, quiet-window duration, and changed position are in the same run directory.

## Gotchas

- The production command key is `command`, as handled by `src/bins/simulator/src/main.rs`; `{"cmd":"pause"}` is not a valid substitute.
- A single frame can already be in flight when pause is sent. The helper discards the short transition interval before measuring the quiet window.
- Goal-complete robots no longer provide useful motion proof; use an early fresh run.
