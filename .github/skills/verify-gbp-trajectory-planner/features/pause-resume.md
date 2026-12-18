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

- **Capture motion.** Run `verify_web_stack.py drive-features --run-dir "$RUN_DIR"`. The `live-fleet-telemetry` result contains moving robots.
- **Pause.** The browser clicks `pause-resume`. Retain the browser's outgoing `{"command":"pause"}` frame, the `simulation PAUSED` simulator log line, and the independent raw `/ws` observer's 700 ms window. No raw `type:"state"` frame may arrive in that window, and browser position must stay fixed.
- **Resume.** Retain the outgoing `{"command":"resume"}` frame and the `simulation RESUMED` log line. A post-resume raw state sample must contain a changed 3D position.
- **Proof.** Keep outgoing commands, raw quiet-window frames, both log lines, changed position, and screenshots in the same run directory.

## Gotchas

- The production command key is `command`, as handled by `src/bins/simulator/src/main.rs`; `{"cmd":"pause"}` is not a valid substitute.
- A single frame can already be in flight when pause is sent. The driver waits 250 ms before measuring the raw 700 ms quiet window.
- `snapshot().paused`, button text, and `lastFrameAt` are browser evidence. They do not replace the raw WebSocket observer.
- Goal-complete robots no longer provide useful motion proof; use an early fresh run.
