# Merge collision avoidance

Merge collision avoidance negotiates shared trajectory space through inter-robot GBP factors as two robots approach the same goal.

## Sub-features

- `merge-route` runs robots `0` and `1` on different merge-scenario routes.
- `merge-factor` creates active inter-robot factors.
- `merge-clearance` exposes neighbour distance while factors are active.

## How to get to it (user POV)

- Launch `config/scenarios/merge.toml`.
- Watch the two robots, their `factors` rows, and `dist3d` rows in the robot panels.
- Enable `Factor links` under `Draw Layers` to render active inter-robot relationships.

## Driving it with verify-stack

Preconditions:

- The run uses `config/scenarios/merge.toml`.
- The map is `maps/test_loop_map.yaml`.
- Doctor reports both robots before their goals.

- **Observe convergence.** Consume production `RobotStateMsg` values until both robot IDs have advanced from their starting positions.
- **Observe coordination.** Retain a sample for either robot with `ir_factor_count > 0`; retain the paired `min_neighbour_dist_3d`.
- **Observe rendering.** Capture `visualiser.png` while the factor link layer is enabled from `config/config.toml`.
- **Proof.** Save the sampled messages, a screenshot from the same run, and the simulator `MONITOR` lines. A factor-positive sample is mandatory.

## Gotchas

- The map is shared by several scenarios; the merge claim comes from robot starts/goals in `config/scenarios/merge.toml`.
- Absence of a factor before robots enter the activation range is expected.
- A final monitor line alone does not prove an active factor. Retain `ir_factor_count`.
