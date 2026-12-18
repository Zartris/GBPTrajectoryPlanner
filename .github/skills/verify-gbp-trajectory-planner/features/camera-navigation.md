# Camera navigation

Camera navigation lets a user orbit or pan the scene, follow a robot, and restore the default view.

## Sub-features

- `camera-orbit` orbits with a left drag.
- `camera-pan` pans with a right drag.
- `camera-follow` follows the selected robot.
- `camera-presets` switches between 3D and top views.
- `camera-reset` restores the default 3D view.

## How to get to it (user POV)

- Focus the browser canvas.
- Drag to orbit or pan.
- Select a robot and choose **Follow**.
- Choose **3D**, **Top**, or **Reset**.

## Driving it with verify-stack

Preconditions:

- A rendered viewer is connected and has robot telemetry.
- A robot is selected for follow mode.

- **Presets.** Click `camera-top`, then `camera-perspective`.
- **Follow.** Click `camera-follow`.
- **Reset.** Click `camera-reset`.
- **Proof.** Run the browser helper and retain its `browser-journey.json` action list plus `viewer-resumed.png`.

## Gotchas

- Follow is disabled until a roster robot is selected.
- Camera state is visual state. Use a browser screenshot to prove the resulting frame.
