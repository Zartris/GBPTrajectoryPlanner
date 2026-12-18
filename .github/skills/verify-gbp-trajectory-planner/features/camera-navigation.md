# Camera navigation

Camera navigation lets a user orbit or pan the scene, follow a robot, leave follow mode, and restore the default overhead camera.

## Sub-features

- `camera-mode` toggles Orbit and Pan with `C`.
- `camera-pan` moves in Pan mode with `W`, `A`, `S`, `D`, or arrow keys.
- `camera-follow` follows each robot with `Tab` and exits with `Escape`.
- `camera-reset` restores the default view with `R`.

## How to get to it (user POV)

- Focus the visualiser window.
- Press `C`, `W`/`A`/`S`/`D`/arrow keys, `Tab`, `Escape`, or `R` as described in `README.md` and implemented in `src/bins/visualiser/src/camera.rs`.

## Driving it with verify-stack

Preconditions:

- A rendered visualiser is connected and has robot telemetry.
- The visualiser window owns keyboard focus.
- Capture one screenshot before and after the camera action.

- **Toggle mode.** Press `C`. `visualiser.log` contains `[cam] C pressed: ...`.
- **Follow.** Press `Tab`. The log contains `[cam] Tab: follow robot <id>`.
- **Exit follow.** Press `Escape`. The log contains `[cam] Escape: back to Orbit`.
- **Reset.** Press `R`. The log contains `[cam] R pressed: reset`.
- **Proof.** Pair each log transition with before/after screenshots from the same window. The helper does not currently synthesize X11 input, so only claim entries exercised through a real focused window event.

## Gotchas

- Keyboard input is ignored while egui owns keyboard input (`egui_wants.wants_any_keyboard_input()`).
- Follow mode cycles only through robots present in `RobotStates`.
- Do not infer camera movement from a keypress log without a resulting visual frame.
