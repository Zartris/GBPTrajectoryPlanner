# GBP Trajectory Planner

Distributed 1D velocity coordination for line-following robots using **Gaussian Belief Propagation**. Each robot follows a directed graph of 3D trajectories and can only control its velocity along its current edge. Robots negotiate at merge nodes through a fully distributed factor graph — no central planner, no pre-assigned yielding rules.

Based on [Patwardhan et al., IEEE RA-L 2023](https://arxiv.org/abs/2203.11618).

## Quick Start

### Native Linux / WSL2 (recommended for testing and debugging)

Install the Rust toolchain:

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
rustup target add riscv32imac-unknown-none-elf
```

On Ubuntu or WSL2, install the native build and X11 runtime packages:

```bash
sudo apt update
sudo apt install build-essential pkg-config \
    libx11-6 libxcursor1 libxi6 libxrandr2 libxinerama1 \
    libxkbcommon-x11-0 libvulkan1 mesa-vulkan-drivers
```

No container is required. The default visualiser build uses X11. Wayland remains
available when its development packages are installed:

```bash
sudo apt install libwayland-dev libxkbcommon-dev
cargo build -p visualiser --features wayland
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

# Terminal 2: Start the visualiser (Bevy 3D window)
DISPLAY=:0 cargo run -p visualiser

# Force the software Vulkan adapter on WSL2/llvmpipe:
DISPLAY=:0 WGPU_ADAPTER_NAME=llvmpipe cargo run -p visualiser

# Force X11 instead of Wayland:
WAYLAND_DISPLAY= DISPLAY=:0 cargo run -p visualiser
```

Available scenarios:
- `config/scenarios/fleet_4.toml` — 4 robots, auto-assigned distributed starts and random goals
- `config/scenarios/merge.toml` — 2 robots from different entry points converging on the same goal
- `config/scenarios/endcollision.toml` — 2 robots on the same route, staggered start positions

The `--config` flag is optional — omitting it uses built-in defaults.

You should see a 3D window with:
- Yellow lines showing the track edges
- Colored spheres at map nodes (grey=waypoint, green=merge, blue=divert, yellow=charger)
- Environment STL meshes (physical track, magnetic lines)
- Coloured cuboid robots moving along their planned trajectories
- Per-robot HUD panels showing velocity, edge position, and inter-robot distance
- A control panel with pause/resume, draw toggles, and metrics

### Visualiser Controls

| Key / Input | Action |
|-------------|--------|
| **Left-drag** | Orbit camera around focus point |
| **Right-drag** | Pan the focus point |
| **Scroll wheel** | Zoom in / out |
| **C** | Toggle camera mode: Orbit ↔ Pan |
| **W / A / S / D** | Move camera (Pan mode) |
| **Arrow keys** | Move camera (Pan mode) |
| **Tab** | Follow camera — cycle through robots |
| **Escape** | Exit follow mode, return to orbit |
| **R** | Reset camera to default overhead view |
| **F1** | Toggle entity inspector *(disabled on software renderer)* |
| **F2** | Toggle metrics overlay |

The Control panel includes:
- **Pause / Resume** — pauses the simulator
- **Draw Layers** — toggle visibility of environment meshes, robot visuals, gizmo layers (with pill-shaped switches)
- **Bulk buttons** — None / All / Flip / Reset for draw toggles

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
cargo test -p visualiser

# Bare-metal build verification (ESP32-C5 target)
cargo build -p gbp-map -p gbp-core -p gbp-comms -p gbp-agent \
    --target riscv32imac-unknown-none-elf
```

## Architecture

```
                    +-------------+
                    |  Visualiser |  Bevy 0.18 + bevy_egui
                    |  (3D view)  |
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
| `visualiser` | Bevy 3D visualiser, WebSocket client | No |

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
  visualiser/   -- Bevy 0.18 + bevy_egui 0.39
config/
  config.toml          -- GBP solver, factor weights, velocity limits, draw toggles
  scenarios/           -- Per-run scenario files (map + robot assignments)
firmware/              -- ESP32-C5 firmware (separate Cargo workspace)
maps/                  -- YAML map files
assets/models/         -- STL meshes (track, mainlines, markers, chassis)
docs/                  -- Design docs and implementation plans
scripts/               -- Setup and flashing scripts
docker/                -- Dev container configuration
```

## Configuration

All GBP tuning parameters, robot physical constraints, and visualisation toggles are in `config/config.toml`. The file is heavily commented — each section explains what every parameter does and how it affects behaviour.

Key sections:
- `[gbp]` — solver parameters (damping, iteration counts, timestep)
- `[gbp.dynamics]` — dynamics factor noise (velocity smoothing strength)
- `[gbp.interrobot]` — collision avoidance (safe distance, activation range, decay)
- `[gbp.velocity_bound]` — BIPM-inspired soft velocity limits
- `[robot]` — post-GBP physical constraints (accel, jerk, speed limits)
- `[visualisation.draw]` — toggle individual rendering elements on/off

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
