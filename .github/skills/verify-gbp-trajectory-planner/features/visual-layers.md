# Visual layers

Visual layers lets a user independently show and hide map, robot, and diagnostic rendering from the `◈ Control` panel.

## Sub-features

- `layers-open` expands `Draw Layers`.
- `layers-individual` toggles a named Environment or Robots switch.
- `layers-bulk` applies `None`, `All`, `Flip`, or `Reset`.
- `layers-gizmos` toggles the `All gizmos` master.

## How to get to it (user POV)

- Expand `Draw Layers` in the `◈ Control` panel.
- Choose a labeled pill switch or one of `None`, `All`, `Flip`, `Reset`.

## Driving it with verify-stack

Preconditions:

- The visualiser is rendered and the map/robots are visible.
- Capture a baseline screenshot.

- **Open controls.** Expand the `Draw Layers` collapsing header. The controls visibly list `Environment`, `Robots`, and `Gizmos`.
- **Toggle one layer.** Choose `Edge lines`. Capture the resulting frame and confirm only edge-line visibility changed.
- **Bulk action.** Choose `None`, then capture a frame with scene layers hidden. Choose `Reset`, then capture the restored configuration.
- **Proof.** Preserve baseline, changed, and restored PNGs plus the chosen label and expected visible delta.

## Gotchas

- Reset returns `DrawConfig::default()`, which differs from values in `config/config.toml`; do not assume reset reproduces the launch screenshot.
- `All gizmos` is a separate Bevy gizmo master, so it is not proof that mesh visibility changed.
- A screenshot must distinguish the affected rendered content; a control-panel pixel change alone is insufficient.
