# Merge collision avoidance

Merge collision avoidance negotiates shared trajectory space through inter-robot GBP factors as two robots approach the same goal.

## Sub-features

- `merge-route` runs robots `0` and `1` on different merge-scenario routes.
- `merge-factor` creates active inter-robot factors.
- `merge-clearance` exposes neighbour distance while factors are active.

## How to get to it (user POV)

- Launch `config/scenarios/merge.toml`.
- Watch the two robots and open either inspector.
- Enable **Factors** to render active inter-robot relationships.

## Driving it with verify-stack

Preconditions:

- The run uses `config/scenarios/merge.toml`.
- The map is `maps/test_loop_map.yaml`.
- Doctor reports both robots before their goals.

- **Observe convergence.** Consume production `RobotStateMsg` values until both robot IDs have advanced from their starting positions.
- **Observe coordination.** Retain a factor-positive sample with `ir_factor_count > 0`, a non-empty `active_factors` list, active timesteps, and `min_neighbour_dist_3d`.
- **Observe rendering.** Capture the Factors layer enabled and disabled while paused. The canvas hashes must differ, and the same factor-positive state must be retained.
- **Proof.** Save the sampled state, enabled/disabled screenshots, their hashes, and matching simulator `MONITOR` lines. A factor-positive sample is mandatory.

## Gotchas

- The map is shared by several scenarios; the merge claim comes from robot starts/goals in `config/scenarios/merge.toml`.
- Absence of a factor before robots enter the activation range is expected.
- A final monitor line alone does not prove an active factor. Retain `ir_factor_count`.
- The current inspector always queries `k=0`; inter-robot factors begin at `k=1`. Use aggregate factor telemetry for this feature and do not claim a detailed `InterRobot` inspection row.
