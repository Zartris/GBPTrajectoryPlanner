# Pause and resume

Pause and resume controls stop the simulator's robot tasks and then return them to motion without restarting the viewer.

## Sub-features

- `pause` queues `{"command":"pause"}` and stops robot-state broadcasts.
- `resume` queues `{"command":"resume"}` and restarts advancing robot state.
- `pause-control` is exposed by the browser toolbar button.

## How to get to it (user POV)

- Choose **Pause** in the browser toolbar.
- Choose **Resume** after the button changes state.

## Driving it with verify-stack

Preconditions:

- `doctor` succeeded with moving telemetry.
- The selected robot has more route remaining than its current `position_s`.

- **Capture motion.** Run `verify_web_stack.py drive-pause-resume --run-dir "$RUN_DIR"`. The `before` snapshot contains both real robots.
- **Pause.** The browser clicks `pause-resume`. `simulator.log` contains `simulation PAUSED`, and the journey proves that `lastFrameAt` and position stay fixed.
- **Resume.** The browser clicks the same control again. `simulator.log` contains `simulation RESUMED`, and `resumed` contains a changed robot position.
- **Proof.** Confirm the actions, both log lines, quiet window, changed position, and screenshots in the same run directory.

## Gotchas

- The production command key is `command`, as handled by `src/bins/simulator/src/main.rs`; `{"cmd":"pause"}` is not a valid substitute.
- A single frame can already be in flight when pause is sent. The browser helper waits 250 ms before measuring the quiet window.
- Goal-complete robots no longer provide useful motion proof; use an early fresh run.
