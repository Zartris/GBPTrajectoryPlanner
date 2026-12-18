# 1D contracts and migration seams

**Tracker:** Zartris/GBPTrajectoryPlanner#15  
**Parent map:** Zartris/GBPTrajectoryPlanner#14  
**Status:** research inventory; planning only, no implementation decisions beyond migration boundaries

## Purpose and scope

This inventory identifies every meaningful scalar arc-length or one-dimensional
coupling in the current code, configuration, scenarios, tests, and relevant
design material. It distinguishes hard contracts from incidental names or
presentation. The goal is to let later tickets preserve the current 1D path
follower while moving shared interfaces toward motion models with full-state
horizon variables.

The standing constraints for all recommendations are:

- Core crates (`gbp-core`, `gbp-agent`, `gbp-comms`, and `gbp-map`) remain
  `no_std` without `alloc`.
- Fixed-capacity `heapless` storage and compile-time capacities remain
  available to embedded targets.
- Existing 1D scenarios retain behavior.
- Motion-model state remains model-private; external interfaces communicate
  model-independent world-space information.
- This document does not choose the exact vector/matrix type, covariance wire
  representation, compression, packet versioning, or HITL-facing policy.

### Classification

- **Hard type/solver contract:** a type, equation, or message layout encodes
  scalar state and cannot express a full-state model without a migration.
- **Hard semantic contract:** the values are technically representable but
  their meaning depends on one-dimensional path progress.
- **Hard policy contract:** behavior assumes the 1D graph route, even if the
  implementation is partially world-space aware.
- **Adapter candidate:** a seam already has world-space data and can become
  model-neutral once its scalar adapter is isolated.
- **Incidental:** naming, labels, or rendering affordances that should change
  after semantics move, but do not themselves block a model.

## Executive conclusions

1. **The deepest migration boundary is the core belief type, not the 3D map.**
   `VariableNode` stores one scalar canonical mean/precision, and
   `LinearizedFactor` plus `FactorGraph` perform scalar messages and Schur
   complements. This prevents a horizon variable from holding a complete
   state such as `(x, y, vx, vy)`.
2. **The minimum safe legacy-preserving boundary is a Motion Model adapter.**
   Put the existing adjacent-`s` dynamics, velocity bounds, route mapping, and
   scalar command extraction behind a 1D motion model while generalized core
   storage operates on that model's fixed state shape.
3. **The existing 3D geometry is reusable.** `gbp-map` already exposes
   position and tangent at edge arc-length. The blocking part is that agent,
   simulation, and communication APIs treat route progress as the state,
   rather than treating world projection as one model-specific projection.
4. **Inter-robot behavior is 3D at its final Jacobian, but 1D everywhere
   around it.** Activation requires shared edge IDs; neighbour predictions are
   scalar global arc-lengths reconstructed through a path; the IR factor then
   marginalizes a scalar external belief. All three boundaries must migrate.
5. **There is no current bridge implementation or GBP firmware integration.**
   They are present as planned design surfaces. The protocol contract in
   `gbp-comms` is therefore the real migration boundary; future bridge and
   firmware work must translate it rather than inventing another state model.
6. **The wire schema has unresolved semantic debt before expansion.**
   `RobotBroadcast.position_s` is route-global, while
   `RobotStateMsg.position_s` is edge-local after `AgentRunner` rewrites it.
   `gbp_timesteps` exists but is never populated. The documented 148-byte
   packet uses the old `MAX_HORIZON`-sized path, while current path capacity is
   `MAX_PATH_EDGES = 32`. These facts belong in the world-space belief ticket.
7. **Presentation is mostly downstream.** Visualiser labels, belief tubes, UI
   `s` displays, and scalar formatting can be adapted after the protocol
   exposes model-independent world beliefs. They should not drive the core
   state design.

## Inventory: hard contracts and migration boundaries

### A. `gbp-core`: solver representation and factor arithmetic

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| C-01 | Hard type/solver | `VariableNode` contains scalar `eta`, `lambda`, `prior_eta`, and `prior_lambda`; `mean()` and `variance()` return `f32` (`crates/gbp-core/src/variable_node.rs:4-32`). | A horizon variable can represent only one scalar degree of freedom. A complete motion state cannot be stored or accumulated. | Generalize the belief container at the core boundary, parameterized by a model's fixed state dimension and fixed information/covariance capacity. Leave the exact matrix encoding to #22. |
| C-02 | Hard type/solver | `LinearizedFactor` contains one scalar Jacobian per connected variable, one scalar residual, and scalar precision; `Factor` currently sees `&[VariableNode]` (`crates/gbp-core/src/factor_node.rs:9-27`). | Vector residuals, multi-component Jacobians, and observation matrices cannot be represented. | Make factor linearization dimension/model aware while retaining a fixed-capacity, no-alloc result. The factor model should define connectivity and output block shapes. |
| C-03 | Hard type/solver | `FactorNode` stores exactly two outgoing scalar messages (`[f32; 2]`). The trait implementation assumes unary or pairwise factors (`crates/gbp-core/src/factor_node.rs:71-88`). | A generalized state needs vector information and factor-state blocks, even for a unary factor. Pairwise/arity limits must be stated independently from state dimension. | Separate factor arity from state dimension. Keep capacities const-generic; do not conflate “two connected variables” with “two scalar messages.” |
| C-04 | Hard type/solver | `FactorGraph` const-generics parameterize horizon `K` and factor capacity `F`, but initialization and all passes are scalar. Pairwise formulas explicitly multiply `f32` `j0`, `j1`, `x0`, and `x1`, then apply scalar cavity precision (`crates/gbp-core/src/factor_graph.rs:16-31`, `:120-295`). | The graph can add more variables/factors but cannot change each variable's state width or perform block information operations. | Parameterize/generalize message accumulation around the Motion Model's state width. Preserve `K`, factor capacity, split iteration, and cavity ownership as independent solver concerns. |
| C-05 | Hard semantic | `DynamicsFactor` connects `(s_k, s_{k+1})`; residual is `(s_{k+1}-s_k)/dt-v_nom`, with Jacobian `[-1/dt, 1/dt]` (`crates/gbp-core/src/dynamics_factor.rs:5-47`). | This is a model-specific 1D constant-speed residual, not a generic dynamics factor. | Move this implementation behind the 1D Motion Model. A 2D model supplies its own transition residual/Jacobian; the core only hosts its factor representation. |
| C-06 | Hard semantic | `VelocityBoundFactor` differentiates adjacent scalar positions to produce one speed, then enforces scalar `v_min <= (s[k+1]-s[k])/dt <= v_max` (`crates/gbp-core/src/velocity_bound_factor.rs:21-177`). | Holonomic speed is a norm over state velocity components; a non-holonomic model may bind path speed and steering/curvature differently. | Keep the scalar barrier as a 1D-model factor. Other models own their legal-bound factor and activation set. |
| C-07 | Hard solver/semantic | `InterRobotFactor` is unary after marginalizing an externally injected scalar belief. It stores scalar `jacobian_a`, `jacobian_b`, `ext_eta_b`, and `ext_lambda_b`, then computes a scalar Schur complement (`crates/gbp-core/src/interrobot_factor.rs:23-132`). | A vector world-state projection and uncertainty cannot be encoded. The external variable's full marginal and the factor-specific cavity information are collapsed into two scalars. | Move world-space projection and external-message-to-block mapping to a model-neutral inter-robot boundary. The collision residual's distance may stay scalar, but its derivatives/messages must act on full state blocks. Defer uncertainty encoding to #18. |
| C-08 | Hard configuration | `GbpConfig` combines generic solver settings with 1D dynamics, scalar velocity bounds, and scalar physical limits in one `Copy` struct (`crates/gbp-core/src/config.rs:10-75`). | There is no model selector or legal-factor schema; fields have no valid interpretation for, for example, `(vx, vy)` or heading. | Compose generic solver configuration with a selected model's fixed-size config and validation. Preserve a legacy 1D default adapter; details belong to #16 after #22. |
| C-09 | Adapter candidate | `iterate_split` separates “internal” from “external” factors, independently of their current math (`crates/gbp-core/src/factor_graph.rs:91-118`; `factor_node.rs:55-69`). | This policy is not itself a 1D blocker, but the enum currently defines which concrete 1D factors are internal/external. | Retain the scheduling concept. Let each model/factor implementation declare local-versus-external participation without encoding motion dimension in the scheduler. |

### B. `gbp-agent`: route state, projection, dynamics, and activation

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| A-01 | Hard semantic | `Trajectory` is an ordered list of `(EdgeId, edge_length)` plus `start_s`; `edge_and_local_s(global_s)` maps route-global progress to an edge and `v_nom_at` tapers scalar speed on the final edge (`crates/gbp-agent/src/trajectory.rs:6-67`). | A 2D planner has no required edge route, and a full state is not represented by path distance. | Recast as a legacy 1D route adapter owned by the 1D model. Keep this file's behavior and tests as the compatibility layer, not as the planner-wide trajectory interface. |
| A-02 | Hard type/semantic | `RobotAgent` stores scalar `position_s`, a current edge, `pos_3d`, a `FactorGraph<MAX_HORIZON, _>`, and an optional scalar `Trajectory`. One dynamics and velocity-bound factor is created for every adjacent horizon pair (`crates/gbp-agent/src/robot_agent.rs:61-126`). | The agent's lifecycle, graph construction, observation, and state fields are assembled around a one-component state. | A model adapter should own state initialization, factor set, observation projection, anchor, and graph construction. `RobotAgent` should own scheduling/comms/lifecycle only. |
| A-03 | Hard semantic | `StepOutput` returns scalar `velocity`, `raw_gbp_velocity`, and scalar `position_s`; `step` anchors variable 0 at observed `position_s` and extracts `(s1-s0)/dt` as command (`crates/gbp-agent/src/robot_agent.rs:49-58`, `:330-402`). | A model command may be velocity vector, acceleration, steering, or state update; observed state may have multiple fields. | Replace scalar extraction with model-owned `observe` and `command_from_horizon` boundaries. Preserve existing `velocity` extraction only in the 1D adapter. |
| A-04 | Hard semantic | Nominal scalar speed and final-edge deceleration are refreshed per current edge and graph variable through route-global `s` (`crates/gbp-agent/src/robot_agent.rs:434-465`). | Goal and tracking behavior is tied to route distance and current graph edge. | Put goal/tracking/speed-prior factors in the model-defined factor set. The later Motion Model ticket must decide which current dynamics behavior is preserved, but this seam must be model-owned. |
| A-05 | Hard policy contract | `update_interrobot_factors` first requires a shared planned edge/current edge. Only then does it project each scalar belief to world space and check 3D distance (`crates/gbp-agent/src/robot_agent.rs:467-561`). | Edge-free 2D robots can never activate factors; parallel or crossing geometry may be filtered incorrectly. | Make predicted world-space proximity the base activation predicate. Shared-edge checking becomes an optional policy implemented only by the 1D adapter, not a mandatory gate. See #20. |
| A-06 | Hard semantic | Both local and neighbour future positions are computed by walking `planned_edges` with scalar `belief_means[k]`. Local and remote route origins, edges, and lengths are assumed to have compatible meaning (`crates/gbp-agent/src/robot_agent.rs:490-532`, `:583-627`). | There is no generic state-to-world projection and no model/time metadata; a heterogeneous remote state cannot be interpreted. | Move each model's state-to-world projection behind a model-local projector. Cross-robot collision logic consumes only a model-independent predicted world belief. |
| A-07 | Hard solver/semantic | IR Jacobians are `d(distance)/d(s_a)` and `d(distance)/d(s_b)`, computed as dot products with edge tangents (`crates/gbp-agent/src/robot_agent.rs:564-672`). | A free-space state has a multi-component derivative, and a non-holonomic state may need model-specific projection. | The motion model supplies `world_position` plus a state Jacobian. Core inter-robot logic consumes the resulting block derivative, with the 1D tangent dot product retained as the 1D implementation. |
| A-08 | Hard semantic/protocol | `cavity_belief_means`, `cavity_belief_vars`, and `make_broadcast` subtract scalar IR factor messages, then broadcast route `s` means/variances (`crates/gbp-agent/src/robot_agent.rs:169-216`, `:696-735`). | Cavity information is factor/edge-specific and cannot be treated as a generic full marginal. Scalar variance cannot express world covariance under vector projection. | Separate (1) local full belief, (2) factor-specific cavity used for a named peer/factor, and (3) public model-independent world belief. Exact representation and compression are #18 work. |
| A-09 | Hard type/semantic | `DynamicConstraints` accepts and stores one scalar velocity and scalar acceleration/jerk limits (`crates/gbp-agent/src/dynamic_constraints.rs:1-88`). | It cannot command vectors or steering-limited dynamics and currently sits after graph solution without a model-neutral command boundary. | Make post-solve constraints a model-owned command/actuation adapter. The 1D adapter retains the scalar smoothing and regression behavior. |
| A-10 | Capacity | `MAX_IR_FACTORS = MAX_HORIZON * MAX_NEIGHBOURS`; `InterRobotFactorSet` keys entries by `(robot_id, timestep k, factor_idx)` (`crates/gbp-agent/src/robot_agent.rs:38-46`; `crates/gbp-agent/src/interrobot_set.rs:13-67`). | State dimension does not affect this count, but factor arity/model-specific factor count may. The capacity is meaningful only while there is at most one IR factor per robot/timestep. | Preserve fixed capacities with a budget derived from model factor topology. The inter-robot identity should remain explicit and not assume a scalar time-variable layout. |

### C. `gbp-comms`: in-process, agent-to-agent, and visualisation protocols

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| M-01 | Hard protocol | `ObservationUpdate` contains `position_s`, scalar `velocity`, and `current_edge` (`crates/gbp-comms/src/lib.rs:27-31`). | A physical/simulator observation cannot carry a full model state or command. | Split transport ownership from a model-owned observation/state payload. Preserve an explicit 1D observation variant/adaptor for existing callers. |
| M-02 | Hard protocol | `RobotBroadcast` carries scalar global route progress, scalar velocity, edge/path metadata, fixed-horizon scalar mean/variance vectors, and optional scalar `GBPTimestep` information (`crates/gbp-comms/src/lib.rs:13-48`). `make_broadcast` leaves `gbp_timesteps` empty. | Route/path fields are required to interpret predictions; the receiving agent cannot consume world predictions from an unknown state shape. | The external agent-to-agent packet must expose model-independent predicted world beliefs and factor/cavity provenance. Model-private state stays local. Keep path fields only in an optional 1D compatibility/activation metadata section. Exact shape is #18. |
| M-03 | Hard protocol/semantic | `RobotStateMsg` mirrors local `current_edge`, `position_s`, scalar `velocity`, plus `[f32; MAX_HORIZON]` scalar means/variances and planned edges (`crates/gbp-comms/src/lib.rs:51-72`). | Simulator, bridge, and visualiser consumers cannot report/render a vector state without schema migration. | Introduce a model-neutral telemetry/state envelope containing world pose, model identifier/representation metadata, and world-belief data. Defer exact versioning/compatibility policy. |
| M-04 | Hard protocol semantic | The value named `position_s` has two meanings: `RobotAgent` observations/broadcasts use route-global progress, while `AgentRunner` puts edge-local `s` into `RobotStateMsg` (`crates/gbp-agent/src/robot_agent.rs:330-338`; `src/bins/simulator/src/agent_runner.rs:80-118`, `:245-263`). | A migration cannot safely infer progress semantics from the field name. Belief means are still route-global while the telemetry `position_s` is edge-local. | Before model selection, define one named coordinate convention or split the values (`route_s`, `edge_s`, or `world_pose`). This is a prerequisite packet/adapter fact, not a new design decision in this inventory. |
| M-05 | Adapter candidate | `RobotBroadcast.pos: [f32; 3]`, `RobotStateMsg.pos_3d`, and `RobotSource` already carry world-space/current-origin information independent of path progress (`crates/gbp-comms/src/lib.rs:36-72`). | The surrounding protocol is still scalar, but these fields already represent the right kind of shared geometry. | Preserve world pose as the common current-state boundary; extend separately from model-private planned state. |
| M-06 | Capacity/wire | `MAX_HORIZON = 12`, `MAX_NEIGHBOURS = 8`, and `MAX_PATH_EDGES = 32` are fixed in `gbp-map` (`crates/gbp-map/src/lib.rs:7-14`). `RobotBroadcast` path and belief collections use different capacities. | Larger vector states/covariances multiply packet and RAM cost quickly; a horizon-wide packet may exceed ESP-NOW's 250-byte bound. | Establish measured upper bounds for every model/encoding and keep static capacities explicit. #18 owns packet representation; #22 owns state dimensions. |
| M-07 | Incidental public naming | `TrajectoryCommand` contains a node goal and fields such as `robot_velocity`, `raw_gbp_velocity` are scalar-facing (`crates/gbp-comms/src/lib.rs:77-82`; `src/bins/visualiser/src/vis_api.rs:318-343`). | Names can become misleading but are not the core mathematical blocker. | Preserve old methods in a 1D compatibility facade if consumers need them; add model-neutral command/state query APIs before renaming. |

### D. `gbp-map`: useful geometry and 1D route-specific assumptions

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| MAP-01 | Adapter candidate | `EdgeGeometry::Line` and `NurbsGeometry` store 3D geometry; `Map::eval_position(edge_id, s)` and `eval_tangent(edge_id, s)` map arc-length to 3D world position/tangent (`crates/gbp-map/src/map.rs:51-93`, `:186-224`). | Arc-length is a parameter, but not the motion state. Treating it as the only route-to-world API blocks state-independent projection if callers bypass an adapter. | Keep these methods as route geometry. The 1D motion model or route adapter calls them; collision/telemetry layers receive world poses without depending on map internals. |
| MAP-02 | Hard semantic at routing boundary | `astar` accepts node IDs, returns only ordered `EdgeId`s, and costs edges by scalar `length/nominal_speed` (`crates/gbp-map/src/astar.rs:1-75`). | Edge-free goals and holonomic free-space routing cannot be represented, though existing 1D routing remains valid. | Keep graph A* as an optional 1D route planner. Simulator config/selectors should allow a model to provide another goal/plan adapter; map-independent goals are #17. |
| MAP-03 | Hard semantic | `SpeedProfile` contains scalar nominal/max/accel/decel values; edge profiles are used directly by dynamics/bounds/constraints (`crates/gbp-map/src/map.rs:33-39`; agent locations Cited A-04/A-09). | Generic models need model-specific admissible limits and may not derive limits from a graph edge. | Keep edge speed profiles as 1D/model inputs. Do not promote them to universal vehicle limits; compose model limits in the model config ticket. |
| MAP-04 | Incidental terminology | Capacity constants and NURBS arc-length tables are named for route/path use, but the geometry itself is 3D and dimension-independent (`crates/gbp-map/src/lib.rs:3-14`; `crates/gbp-map/src/nurbs.rs:1-125`). | “Arc length” is inherently 1D but does not block a planner that does not use the route adapter. | No map rewrite required for the first 2D proof. Add separate motion-world geometry only when an actually model-specific consumer requires it. |

### E. Simulator and scenarios

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| S-01 | Hard semantic/type | `PhysicsState` owns only global route `position_s`, scalar `velocity`, and `total_length`; it integrates `s += v*dt` (`src/bins/simulator/src/physics.rs:1-31`). | It cannot simulate state transitions, and world pose is always derived from a route. | Define a motion-model-owned simulation state/step adapter. Preserve this implementation as the 1D physics backend. |
| S-02 | Hard semantic | `AgentRunner` stores `(EdgeId, length)` trajectory data, maps global `s` to local edge `s`, evaluates a world pose, and drives `RobotAgent::step(global_s)`. It emits scalar command/means/variances (`src/bins/simulator/src/agent_runner.rs:12-131`, `:169-182`). | Simulator orchestration and diagnostics are coupled to the path-follower coordinate. | Split runner lifecycle from model adapters. A selected model adapter maps its physical state to a model observation, command application, and world telemetry. |
| S-03 | Hard semantic | The main simulator resolves scenario start/goal node names, runs graph A*, builds edge-length trajectories, and creates physics total path length (`src/bins/simulator/src/main.rs:29-43`, `:151-224`). | The scenario launcher cannot construct edge-free 2D goals or model-specific initial states. | Scenarios should select a motion model and provide a model-specific initial/goal payload; the 1D parser translates node names into its route plan. Detailed schema is #16/#17. |
| S-04 | Adapter candidate | Collision monitoring derives current 3D positions from edge/local `s`, then computes pairwise world distance (`src/bins/simulator/src/main.rs:226-306`). | It uses the 1D adapter to obtain world pose, but the collision metric itself is already dimension-neutral. | Feed the monitor a shared world-pose telemetry interface; keep route evaluation in the model adapter. |
| S-05 | Hard semantic/tests | Existing scenario files use only map names plus graph node `start`/`goal`; `RobotEntry` and `ScenarioSection` expose no motion-model or world-pose fields (`src/bins/simulator/src/toml_config.rs:166-194`; `config/scenarios/*.toml`). | The data schema cannot select 1D versus 2D or initialize heterogeneous state. | Add a versioned/model-aware scenario extension while preserving old node-goal files as the legacy 1D default. Configuration composition belongs to #16. |
| S-06 | Incidental/compatibility | Logs and diagnostics use `s`, `cmd_v`, `gbp_v`, and belief spread in metres (`src/bins/simulator/src/agent_runner.rs:213-240`). | They assume one scalar progress unit but do not shape the solver. | Make these model-provided metrics or explicit legacy diagnostics after the model/state telemetry boundary exists. |

### F. Visualiser and diagnostics

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| V-01 | Hard protocol mirror | Visualiser `RobotState` copies `position_s`, scalar velocity, planned edges, and fixed scalar belief arrays; update is a field-for-field copy of `RobotStateMsg` (`src/bins/visualiser/src/state.rs:95-157`). | A 2D/higher model cannot enter the render state without first changing the shared protocol. | Keep render state as a consumer of the model-neutral telemetry envelope. Any legacy `edge+s` fields should be optional model metadata. |
| V-02 | Hard semantic | Belief tube positions walk planned edges with each scalar mean, and tube radius is `sqrt(belief_vars[k])` (`src/bins/visualiser/src/robot_render.rs:34-140`, `:259-318`). | This is not a representation of projected multivariate uncertainty; a covariance cannot be rendered this way. | Render predicted world means and projected world uncertainty supplied by the protocol, not solver-private state. The 1D adapter may produce the existing means/radii for regression. Exact uncertainty #18. |
| V-03 | Hard semantic/presentation boundary | Robot transform uses `current_edge + position_s`, and orientation uses the map tangent (`src/bins/visualiser/src/robot_render.rs:200-215`). | A vector-state robot has a pose/velocity/heading not necessarily defined by an edge tangent. | Prefer a protocol-provided world pose/orientation for rendering, with an existing 1D producer filling it by route projection. |
| V-04 | Hard public API | `VisApi::robot_velocity` returns scalar speed and `robot_edge` returns `(EdgeId, s)` (`src/bins/visualiser/src/vis_api.rs:298-344`). | Addons cannot query a model-neutral state, so an adapter-specific API leaks through the visualisation facade. | Add world-pose/model-state summary queries first. Keep scalar methods as explicitly 1D compatibility methods. |
| V-05 | Hard diagnostic protocol | `InspectResponse` and the inspector display scalar mean, variance, eta, lambda, and fixed factor message scalars (`src/bins/visualiser/src/state.rs:176-192`; `src/bins/visualiser/src/inspector.rs:19-166`). | A block belief/factor cannot be inspected meaningfully through scalar fields. | Treat inspection as debug telemetry with model-aware serialization, separate from production collision/world-belief exchange. Details remain a tooling ticket, not a constraint on the core state decision. |
| V-06 | Incidental | UI labels such as `cmd_v`, `gbp_v`, `edge ... s=`, and “belief tubes” are presentation names (`src/bins/visualiser/src/ui.rs:279-289`). | No mathematical block, but labels would communicate the wrong coordinate for 2D. | Rename/decorate only after the model-neutral state exists. Do not redesign core types to preserve these names. |

### G. Bridge and firmware

The repository's current root workspace has no `bridge` member; its members are
the four core crates, simulator, and visualiser (`Cargo.toml:1-10`). A bridge
is described in the planned design and should therefore be treated as a future
consumer of the protocol, not an existing contract that can be edited in this
ticket.

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| B-01 | Planned hard protocol | The architecture document specifies bridge/simulator/hardware deployment and an ESP-NOW packet containing edge, `position_s`, scalar velocity, planned edges, and scalar timestep information. Its example claims 148 bytes at `K=12` (`docs/gbp_merge_design.md:704-760`, `:839-862`). | A future bridge would encode the 1D schema if implemented from this plan. The estimate is no longer authoritative because current path capacity is 32 and the planned `GBPTimestep` contents are not populated. | Update the bridge requirement only through the model-neutral `gbp-comms` protocol. Any wire compatibility implementation belongs after #18. |
| FW-01 | Current adapter/status | Firmware `gbp` and `physics` modules are comments/stubs; `firmware/Cargo.toml` currently does not depend on the four GBP crates. The actual radio payload is only world `Pose` plus robot/sequence (`firmware/src/bins/esp32c5/src/gbp/mod.rs`; `firmware/src/bins/esp32c5/src/physics/mod.rs`; `firmware/src/bins/esp32c5/src/comms/mod.rs:1-150`; `firmware/src/bins/esp32c5/Cargo.toml:1-77`). | This is not yet a 1D coupling in executing firmware, but it is a sharp boundary: the future GBP port must not silently recreate desktop assumptions or heap use. | First make the fixed-capacity, no-alloc core protocol/model available; then port agent/physics separately. Firmware world pose is a useful common transport concept, not a complete GBP belief packet. |
| FW-02 | Planned hard semantic | The physics stub explicitly describes arc-length integration and edge advancement, and design docs prescribe `s += v*dt` (`firmware/src/bins/esp32c5/src/physics/mod.rs:1-3`; `docs/gbp_merge_design.md:809-837`). | If implemented literally, firmware command/state integration would duplicate the simulator's 1D state. | Use the selected model's no-alloc physics/command adapter, not a firmware-specific reinterpretation of planner variables. The 1D adapter is the first implementation path for compatibility. |
| FW-03 | Capacity/constraint | Firmware networking is `postcard` plus `heapless`; ESP-NOW has a 250-byte packet constraint documented in the design. Core crates must remain no `alloc`, while the firmware crate itself currently enables the ESP allocator for radio/runtime support (`docs/gbp_merge_design.md:839-874`; `firmware/src/bins/esp32c5/Cargo.toml:8-40`). | Expanded vectors/covariances and model metadata can exceed packet/RAM limits even if mathematically correct. | Budget actual serialized bytes, fixed scratch, and per-robot state for each chosen model/representation. Do not move dynamic allocation into the core crates to solve the wire problem. |

### H. Configuration, scenarios, and limits

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| CFG-01 | Hard schema | TOML parsing flattens solver, 1D dynamics, scalar velocity barriers, and scalar physical constraints directly into `GbpConfig` (`src/bins/simulator/src/toml_config.rs:10-84`). | There is no model choice and fields cannot be validated against a model/factor set. | Compose solver config with model config behind a selected `MotionModel`. Preserve absent model selection as the legacy 1D default during migration. Details #16. |
| CFG-02 | Hard semantic | `config/config.toml` explains variables as route positions and configures speed, acceleration, jerk, and scalar velocity bounds (`config/config.toml:33-163`). | A 2D model's state/command limits are not described, so consumers may apply 1D names to unrelated semantics. | Group model-specific keys under a model section and document units/state components. Do not decide all 2D controls here. |
| CFG-03 | Hard capacity | Runtime config and visualization assume `MAX_HORIZON = 12` and fixed arrays; settings hot-update only values already represented by `GbpConfig` (`src/bins/simulator/src/toml_config.rs:86-157`; `src/bins/visualiser/src/state.rs:264-391`). | State width and factor set cannot be selected per runtime; changing dimension remains a compile-time/restart concern unless #22 decides otherwise. | Keep each model's dimension/capacity compile-time fixed for embedded safety. Runtime selection may select among compiled model adapters, never dynamically allocate state blocks. |

### I. Tests and regression contracts

| ID | Category | Current contract and primary sources | Why it blocks dimension-general models | Recommended migration boundary |
|---|---|---|---|---|
| T-01 | Hard regression | Core tests assert scalar canonical means/variances, `(s1-s0)/dt` residual/Jacobian, and convergence to scalar progress (`crates/gbp-core/tests/factor_test.rs:1-66`; `graph_test.rs:1-57`). | These tests intentionally pin the old math and will fail if generalized blindly. | Retain unchanged as the 1D model conformance suite; add model-generic invariants only at the generalized boundary. |
| T-02 | Hard regression | `Trajectory` tests assert edge-local mapping and final-edge speed taper (`crates/gbp-agent/tests/trajectory_test.rs:1-55`). | The legacy route adapter's semantics need to survive refactoring. | Move these tests with or directly alongside the 1D route/model adapter rather than deleting them. |
| T-03 | Hard regression | Agent tests assert positive scalar velocity; simulator tests assert global/edge `s` conversion and 3D clearance using edge paths (`crates/gbp-agent/tests/robot_agent_test.rs:1-37`; `src/bins/simulator/src/agent_runner.rs:300-423`; `src/bins/simulator/tests/m3_clearance.rs`; `src/bins/simulator/tests/m4_merge.rs`). | They conflate model behavior with runner/transport behavior and provide the principal 1D acceptance baseline. | Keep a regression slice for the full legacy 1D pipeline, then add model-neutral tests for world pose/activation and later 2D acceptance. Acceptance scenarios belong to #19. |
| T-04 | Protocol regression | Communication and WebSocket tests construct scalar `position_s`, velocity, and fixed belief arrays and assert JSON round trips (`crates/gbp-comms/tests/comms_test.rs`; `src/bins/visualiser/src/ws_client.rs:138-220`). | A schema migration can silently break older clients/visualisers. | Add golden compatibility tests for the legacy schema before changing it; test new model-neutral fields separately. Do not decide wire versioning policy here. |

## Incidental names and presentation to leave downstream

The following strings do not establish a mathematical contract and should not
be used to justify core API shape:

- `s`, `s_k`, `position_s`, `cmd_v`, `gbp_v`, and “velocity trajectory” in
  comments/logs/UI.
- `belief_tubes`, `uncertainty_bars`, “vertical bars,” and “mean dots” as
  visual implementation terms.
- `RobotArrow`, chassis orientation, planned-path dashes, and factor-link
  positions.
- “1D” in document titles and milestone labels.
- `current_edge` and `planned_edges` as **metadata**. They are a hard input
  to the legacy policy currently, but the names themselves are incidental.

These become work only after the world-pose/state and protocol seams move.

## Minimum dependency-ordered migration map

This is a dependency map, not an implementation plan and not a decision about
the eventual public Rust API.

| Order | Migration unit | Depends on | Exit condition |
|---|---|---|---|
| 0 | Characterize legacy behavior | None | Existing 1D scalar factor, route, clearance, merge, physics, config, and JSON tests are explicit and repeatable. |
| 1 | Define Motion Model fixed-state contract | 0, #22 | State width, factors, observation/command projection, world projection, and fixed capacities have implementation-ready boundaries without allocating. |
| 2 | Generalize core belief/factor message blocks | 1 | Core `FactorGraph` accumulates fixed-shape state blocks and cavity information; scalar arithmetic is isolated in the 1D adapter. |
| 3 | Port the existing 1D model | 2 | Current dynamics, velocity bound, trajectory map, speed profile, scalar constraints, anchor, and command extraction pass the legacy suite unchanged. |
| 4 | Separate inter-robot world projection and activation | 1-3, #18/#20 | A collision factor operates on model-independent predicted world data; shared-edge gating is optional 1D policy. |
| 5 | Migrate agent-to-agent and visualisation protocol | 4 | Wire/JSON fields identify world belief/pose without leaking model-private state; legacy `s` semantics have explicit adapters or compatibility names. |
| 6 | Introduce simulator/visualiser model adapters | 5, #17 | Physics, commands, rendering, diagnostics, and scenarios no longer reconstruct full state from edge-local `s`; 1D still passes. |
| 7 | Compose config and scenarios | 1, 6, #16 | A selected compiled model supplies legal factor and vehicle config; old node-goal TOML maps to legacy 1D defaults and invalid combinations fail early. |
| 8 | Port bridge and firmware consumers | 5-7, #18 | Translated packets respect actual serialized-byte, fixed RAM, no-alloc core, and ESP-NOW budgets; no 1D field is reintroduced as a hidden protocol assumption. |
| 9 | Add 2D/heterogeneous verification, then 3D proof | 6-8, #19 | Existing 1D behavior, edge-free 2D coordination, heterogeneous exchange, and 3D projection viability are measured separately. |

## Facts required by the Motion Model ticket (#22)

1. Every horizon entry is currently one scalar information-form variable.
   `eta = lambda * mean`; prior and incoming factor messages are added into the
   same scalar fields.
2. A generalized Motion Model must own at least:
   state width, legal factor set, observation-to-anchor mapping, transition
   residuals/Jacobians, limits, command extraction, command/physics
   constraints, and state-to-world position/Jacobian projection.
3. Current graph arity is unary or pairwise, but arity is separate from state
   dimension. Fixed capacities must budget:
   - horizon variables;
   - per-variable state and information storage;
   - factor result and outgoing-message storage;
   - one state model's maximum factor count.
4. Current permanent factors are `Dynamics` and `VelocityBound`, one per
   adjacent timestep pair. Current external factors are one per
   `(neighbour, timestep)`.
5. The solver's internal/external iteration split and factor lifetime are
   scheduler concerns and can survive independently of scalar state.
6. The 1D model's public semantic output is a scalar commanded velocity
   derived from the first two route-progress beliefs. That extraction should
   become model-private rather than a core graph convention.
7. Route-to-world mapping is `global_s -> (EdgeId, local_s) -> position,
   tangent`. This is a concrete 1D projector available as a compatibility
   implementation for the first Motion Model.
8. `GbpConfig` is `Copy` today, but it mixes generic solver parameters with a
   1D factor/vehicle model. A future composition must keep embedded-friendly
   fixed storage; the exact type technique is intentionally unresolved.

## Facts required by the world-space belief ticket (#18)

1. Agents currently broadcast horizon means and variances in route-global
   `s`, together with the complete planned edge list needed to interpret them.
   These are not world-space beliefs.
2. The receiving agent reconstructs each remote prediction by summing edge
   lengths, evaluating the map, and using the map tangent for a scalar
   derivative.
3. The IR residual is currently scalar distance and the external robot is
   marginalized out before a unary message reaches the local variable. A
   world-space exchange therefore needs enough information to linearize the
   distance factor and honor external uncertainty, but does not imply that
   model-private state crosses the wire.
4. The current broadcast is labeled a cavity, but it is produced by
   subtracting all IR factor messages from each variable. For multiple
   neighbours, this is not interchangeable with a particular peer's
   factor-specific cavity or a full marginal. The standing parent-map
   distinction must be preserved.
5. Predicted values are indexed by `k`, but the packet has no timestamp,
   tick/iteration identity, horizon start time, or motion-model identifier.
   Equal `k` is the only synchronization convention.
6. `gbp_timesteps` is present in `RobotBroadcast` but left empty. It should
   not be assumed to be the current transport representation merely because
   the type exists.
7. The protocol also carries a current 3D pose. This is already reusable as
   current world geometry; future predicted world beliefs should not replace
   or duplicate it accidentally.
8. `RobotStateMsg.position_s` is edge-local, while `RobotBroadcast.position_s`
   and all broadcast belief means are route-global. Name and semantics must
   be explicit in any compatibility or replacement schema.
9. ESP-NOW's existing planning note gives a 148-byte, K=12 old 1D packet
   estimate under 250 bytes. Current `planned_edges` capacity is 32, so that
   estimate is not a measured constraint for today's `RobotBroadcast`.
10. The representation must be budgeted against both the 250-byte packet and
    fixed RAM/stack capacities with `K=12`, eight neighbours, and every
    supported model's state width. Core-side allocation is not permitted.

## New sharp fog surfaced

These are facts or unresolved seams, not newly created sibling issues:

1. **Global-versus-local `position_s`.** This can silently make a compatibility
   adapter wrong even if field types still compile.
2. **Unpopulated `gbp_timesteps`.** The apparent wire abstraction is dead data
   today; its intended semantic is not established.
3. **Packet estimate drift.** The documented 148 bytes uses the old
   horizon-sized planned-edge array, while current path capacity is 32 and
   actual firmware is still only sending pose.
4. **Cavity scope.** The broadcast removes every IR contribution, then one
   neighbour treats that result as its external cavity. The world-belief
   ticket must define peer/factor provenance rather than relabel it.
5. **Prediction alignment.** There is no timebase/version/model metadata; the
   protocol assumes all agents derive meaning and timing from the same `k`.
6. **Firmware status mismatch.** The architecture describes an integrated GBP
   firmware path that is not present in the current crate dependencies or
   module code. A bridge is likewise absent from the workspace.
7. **Geometry-versus-state validation.** Existing 3D distance monitoring and
   edge/tangent projection are useful, but none verifies that scalar variance
   is a correct world uncertainty after projection. A later acceptance ticket
   should distinguish “position is correct” from “belief uncertainty is
   valid.”

## Questions intentionally left to later tickets

- Exact fixed vector/matrix type and generic block shapes: #22.
- Cavity projection, covariance representation, compression, packet format,
  timestamp alignment, and byte budget: #18.
- Activation topology and optional route-edge filters: #20.
- Model selection, config composition, restart versus compiled selection,
  and invalid-combination validation: #16.
- Simulator/visualiser state, goal, pose, and command schema: #17.
- Acceptance scenarios and measurable legacy/hybrid/2D/3D thresholds: #19.

No HITL policy (for example, yield assignment, goal semantics, or display of
uncertainty) is selected here.

## Source register

The inventory above is based on the following primary repository locations:

| Area | Primary files |
|---|---|
| Core state/factors | `crates/gbp-core/src/variable_node.rs`, `factor_node.rs`, `factor_graph.rs`, `dynamics_factor.rs`, `velocity_bound_factor.rs`, `interrobot_factor.rs`, `config.rs` |
| Agent | `crates/gbp-agent/src/robot_agent.rs`, `trajectory.rs`, `dynamic_constraints.rs`, `interrobot_set.rs` |
| Protocol | `crates/gbp-comms/src/lib.rs`, `crates/gbp-comms/tests/comms_test.rs` |
| Map/routing | `crates/gbp-map/src/lib.rs`, `map.rs`, `nurbs.rs`, `astar.rs` |
| Simulator | `src/bins/simulator/src/physics.rs`, `agent_runner.rs`, `sim_comms.rs`, `toml_config.rs`, `main.rs` |
| Visualiser | `src/bins/visualiser/src/state.rs`, `robot_render.rs`, `vis_api.rs`, `inspector.rs`, `ui.rs`, `ws_client.rs` |
| Firmware | `firmware/src/bins/esp32c5/Cargo.toml`, `src/gbp/mod.rs`, `src/physics/mod.rs`, `src/comms/mod.rs` |
| Config/scenarios | `config/config.toml`, `config/scenarios/*.toml` |
| Tests | core, agent, comms, and simulator test files cited in section I |
| Relevant design | `docs/gbp_merge_design.md`, `docs/adding_a_factor.md`, `docs/firmware/architecture.md`, `docs/firmware/esp-now-implementation.md` |
