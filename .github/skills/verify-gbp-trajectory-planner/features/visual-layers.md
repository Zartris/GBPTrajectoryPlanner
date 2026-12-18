# Visual layers

Visual layers lets a user independently show and hide map, robot, and diagnostic rendering from the **View layers** panel.

## Sub-features

- `layers-track` toggles track geometry.
- `layers-scene` toggles nodes, robots, and grid.
- `layers-debug` toggles routes, beliefs, and factors.

## How to get to it (user POV)

- Choose a named button in **View layers**.

## Driving it with verify-stack

Preconditions:

- The browser viewer is rendered and the map and robots are visible.
- Capture the baseline `viewer.png`.

- **Toggle one layer.** Click `layer-factors`. Its `aria-pressed` value must change.
- **Restore.** Click the same button again. Its state must match the baseline.
- **Proof.** Run the browser helper and retain the journey action, state delta, and screenshots.

## Gotchas

- A control-state change alone does not prove rendered visibility. Pair it with a screenshot or renderer assertion.
