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

- **Pause.** Pause the simulation first so moving robots cannot create unrelated pixel changes.
- **Toggle every layer.** For `track`, `nodes`, `robots`, `paths`, `beliefs`, `factors`, and `grid`, capture the canvas enabled and disabled.
- **Restore.** Click each control again and require `aria-pressed="true"`.
- **Proof.** Run `drive-features` and retain the enabled/disabled screenshots and unequal SHA-256 hashes under `layers/`.

## Gotchas

- A control-state change alone does not prove rendered visibility. Pair it with a screenshot or renderer assertion.
- A layer with no geometry in the current scenario cannot prove a rendered delta. Record that as an unmet scenario precondition.
