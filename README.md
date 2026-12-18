# GBP Trajectory Planner

Distributed 1D velocity coordination for line-following robots using **Gaussian Belief Propagation**. Each robot follows a directed graph of 3D trajectories and can only control its velocity along its current edge. Robots negotiate at merge nodes through a fully distributed factor graph — no central planner, no pre-assigned yielding rules.

Based on [Patwardhan et al., IEEE RA-L 2023](https://arxiv.org/abs/2203.11618).

## Quick Start

### Native Linux / WSL2

Install the Rust and Node.js toolchains:

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
rustup target add riscv32imac-unknown-none-elf
```

On Ubuntu or WSL2, install the native build packages:

```bash
sudo apt update
sudo apt install build-essential pkg-config
```

Install the browser viewer dependencies:

```bash
cd web-viewer
npm ci
cd ..
```

### Optional container

The container is useful for a reproducible full development environment, but is
not required for native testing or debugging:

```bash
cd docker
docker compose -f docker-compose.dev.yml up -d
docker exec -it gbptrajectoryplanner-sandbox bash
```

### Running

```bash
# Terminal 1: Start the simulator with a scenario
cargo run -p simulator -- --config config/config.toml --scenario config/scenarios/fleet_4.toml

# Terminal 2: Start the browser viewer
cd web-viewer
npm run dev
```

Available scenarios:
- `config/scenarios/fleet_4.toml` — 4 robots, auto-assigned distributed starts and random goals
- `config/scenarios/merge.toml` — 2 robots from different entry points converging on the same goal
- `config/scenarios/endcollision.toml` — 2 robots on the same route, staggered start positions

The `--config` flag is optional — omitting it uses built-in defaults.

Open `http://localhost:5173`. The viewer shows:
- Yellow lines showing the track edges
- Colored spheres at map nodes (grey=waypoint, green=merge, blue=divert, yellow=charger)
- Coloured cuboid robots moving along their planned trajectories
- Robot roster and inspector panels with velocity, edge position, and inter-robot distance
- Browser controls for pause/resume, time scale, draw layers, and camera presets
- Performance and connection status

### Viewer controls

| Key / Input | Action |
|-------------|--------|
| **Left-drag** | Orbit camera around focus point |
| **Right-drag** | Pan the focus point |
| **Scroll wheel** | Zoom in / out |
| **3D / Top** | Switch camera preset |
| **Follow** | Follow the selected robot |
| **Reset** | Restore the default 3D view |

The viewer includes:
- **Pause / Resume** — controls the simulator through its production WebSocket
- **View layers** — independently toggles physical track, mainlines, markers, nodes,
  edges, robots, planned paths, beliefs, factors, uncertainty bars, path traces,
  communication radius, IR safety markers, colliders, collisions, and grid;
  None / All / Flip / Reset apply bulk presets
- **Robot inspector** — exposes velocity, route position, distance, and factor count

### Running Tests

```bash
# All workspace tests
cargo test --workspace

# Individual crate tests
cargo test -p gbp-map
cargo test -p gbp-core
cargo test -p gbp-comms
cargo test -p gbp-agent
cargo test -p simulator

# Browser build
cd web-viewer
npm run build

# Bare-metal build verification (ESP32-C5 target)
cargo build -p gbp-map -p gbp-core -p gbp-comms -p gbp-agent \
    --target riscv32imac-unknown-none-elf
```

## Architecture

```
                    +-------------+
                    | Web viewer |  React + Three.js
                    |  (browser) |
                    +------+------+
                           | WebSocket (JSON)
                    +------+------+
                    |  Simulator  |  Tokio + axum
                    |  (N robots) |
                    +------+------+
                           |
              +------------+------------+
              |            |            |
         +----+----+  +---+---+  +-----+-----+
         | gbp-map |  |gbp-core|  | gbp-comms |
         | (paths) |  | (GBP)  |  | (messages)|
         +---------+  +--------+  +-----------+
              |            |            |
         +----+------------+------------+----+
         |           gbp-agent               |
         |    (per-robot coordination)       |
         +-----------------------------------+
```

### Crates

| Crate | Purpose | `no_std` |
|-------|---------|----------|
| `gbp-map` | Map topology, NURBS curves, A* pathfinding | Yes |
| `gbp-core` | GBP algorithm, factor graph, message passing | Yes |
| `gbp-comms` | Message types, `CommsInterface` trait | Yes |
| `gbp-agent` | Robot agent, trajectory tracking, factor lifecycle | Yes |
| `simulator` | Desktop simulator, WebSocket server | No |
| `web-viewer` | Browser 3D viewer, WebSocket client | No |

All four core crates compile for `riscv32imac-unknown-none-elf` (ESP32-C5) without `alloc`.

## Project Structure

```
crates/
  gbp-core/     -- Factor trait, FactorGraph, GbpConfig, DynamicsFactor, InterRobotFactor
  gbp-agent/    -- RobotAgent, trajectory tracking, inter-robot factor lifecycle
  gbp-comms/    -- All message types, CommsInterface trait
  gbp-map/      -- Map, Node, Edge, NURBS eval, arc-length table, A*
src/bins/
  simulator/    -- Tokio + axum, all agents in-process
web-viewer/     -- React + Three.js browser viewer
config/
  config.toml          -- GBP solver, factor weights, velocity limits
  scenarios/           -- Per-run scenario files (map + robot assignments)
firmware/              -- ESP32-C5 firmware (separate Cargo workspace)
maps/                  -- YAML map files
docs/                  -- Design docs and implementation plans
scripts/               -- Setup and flashing scripts
docker/                -- Dev container configuration
```

## Configuration

All GBP tuning parameters and robot physical constraints are in `config/config.toml`. The file explains how each parameter affects behavior.

Key sections:
- `[gbp]` — solver parameters (damping, iteration counts, timestep)
- `[gbp.dynamics]` — dynamics factor noise (velocity smoothing strength)
- `[gbp.interrobot]` — collision avoidance (safe distance, activation range, decay)
- `[gbp.velocity_bound]` — BIPM-inspired soft velocity limits
- `[robot]` — post-GBP physical constraints (accel, jerk, speed limits)

Scenarios are separate TOML files in `config/scenarios/`. Each defines the map and robot start/goal assignments (by node name) or auto-assignment for fleet mode.

## Firmware (ESP32-C5)

```bash
# Flash all connected probes
bash scripts/flash-all.sh

# Flash a single probe
bash scripts/flash-device.sh <index>

# Monitor serial output
bash scripts/monitor.sh
```

See [PROBE_GUIDE.md](PROBE_GUIDE.md) for WSL2 USB passthrough setup.

## License

See [LICENSE](LICENSE) for details.
