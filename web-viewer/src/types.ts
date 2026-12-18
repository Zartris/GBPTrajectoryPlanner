export type Point3 = [number, number, number];

export interface ViewerStatus {
  scenario: string;
  map_id: string;
  robot_count: number;
  d_safe: number;
  websocket_path: string;
}

export interface ViewerNode {
  id: number;
  position: Point3;
  kind: 'waypoint' | 'merge' | 'divert' | 'charger' | 'toploader' | 'discharge';
}

export interface ViewerEdge {
  id: number;
  start: number;
  end: number;
  length: number;
  points: Point3[];
}

export interface ViewerMap {
  map_id: string;
  nodes: ViewerNode[];
  edges: ViewerEdge[];
}

export interface GbpConfig {
  msg_damping: number;
  internal_iters: number;
  external_iters: number;
  sigma_dynamics: number;
  gbp_timestep: number;
  d_safe: number;
  sigma_interrobot: number;
  ir_activation_range: number;
  ir_decay_alpha: number;
  front_damping: number;
  v_min: number;
  v_max_default: number;
  vb_kappa: number;
  vb_margin: number;
  vb_max_precision: number;
  max_accel: number;
  max_jerk: number;
  max_speed: number;
  init_variance: number;
  anchor_precision: number;
}

export interface RobotState {
  robot_id: number;
  current_edge: number;
  position_s: number;
  velocity: number;
  pos_3d: Point3;
  source: 'Simulated' | 'Hardware';
  belief_means: number[];
  belief_vars: number[];
  planned_edges: number[];
  active_factors: number[];
  ir_factor_count: number;
  active_ir_timesteps: number[];
  raw_gbp_velocity: number;
  min_neighbour_dist_3d: number;
}

export interface CollisionEvent {
  robot_a: number;
  robot_b: number;
  pos: Point3;
  dist: number;
}

export interface InspectFactor {
  kind: string;
  msg_eta: number;
  msg_lambda: number;
}

export interface InspectResponse {
  robot_id: number;
  variable_k: number;
  mean: number;
  variance: number;
  factors: InspectFactor[];
}

export type LayerKey = 'track' | 'nodes' | 'robots' | 'paths' | 'beliefs' | 'factors' | 'grid';
export type LayerVisibility = Record<LayerKey, boolean>;

export type ConnectionState =
  | { kind: 'connecting' }
  | { kind: 'online' }
  | { kind: 'stale' }
  | { kind: 'offline'; message: string };

export type CameraPreset = 'perspective' | 'top';

export interface RobotOrientation {
  pitch: number;
  yaw: number;
  roll: number;
}

export type SimulationCommand =
  | { command: 'pause' }
  | { command: 'resume' }
  | { command: 'step'; ticks: number }
  | { command: 'set_timescale'; scale: number }
  | { command: 'set_params'; params: GbpConfig }
  | { command: 'inspect'; robot_id: number; variable_k: number };

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null;
}

function isFiniteNumber(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

function parseNumberArray(value: unknown): number[] | null {
  if (!Array.isArray(value) || !value.every(isFiniteNumber)) return null;
  return value;
}

function parsePoint3(value: unknown): Point3 | null {
  const values = parseNumberArray(value);
  if (!values || values.length !== 3) return null;
  const [x, y, z] = values;
  if (x === undefined || y === undefined || z === undefined) return null;
  return [x, y, z];
}

function parseNodeKind(value: unknown): ViewerNode['kind'] | null {
  switch (value) {
    case 'waypoint':
    case 'merge':
    case 'divert':
    case 'charger':
    case 'toploader':
    case 'discharge':
      return value;
    default:
      return null;
  }
}

export function parseViewerStatus(value: unknown): ViewerStatus | null {
  if (!isRecord(value)) return null;
  if (
    typeof value.scenario !== 'string'
    || typeof value.map_id !== 'string'
    || !Number.isInteger(value.robot_count)
    || !isFiniteNumber(value.d_safe)
    || typeof value.websocket_path !== 'string'
  ) {
    return null;
  }
  return {
    scenario: value.scenario,
    map_id: value.map_id,
    robot_count: Number(value.robot_count),
    d_safe: value.d_safe,
    websocket_path: value.websocket_path,
  };
}

export function parseViewerMap(value: unknown): ViewerMap | null {
  if (!isRecord(value) || typeof value.map_id !== 'string') return null;
  if (!Array.isArray(value.nodes) || !Array.isArray(value.edges)) return null;

  const nodes: ViewerNode[] = [];
  for (const candidate of value.nodes) {
    if (!isRecord(candidate) || !Number.isInteger(candidate.id)) return null;
    const position = parsePoint3(candidate.position);
    const kind = parseNodeKind(candidate.kind);
    if (!position || !kind) return null;
    nodes.push({ id: Number(candidate.id), position, kind });
  }

  const edges: ViewerEdge[] = [];
  for (const candidate of value.edges) {
    if (
      !isRecord(candidate)
      || !Number.isInteger(candidate.id)
      || !Number.isInteger(candidate.start)
      || !Number.isInteger(candidate.end)
      || !isFiniteNumber(candidate.length)
      || !Array.isArray(candidate.points)
    ) {
      return null;
    }
    const points: Point3[] = [];
    for (const candidatePoint of candidate.points) {
      const point = parsePoint3(candidatePoint);
      if (!point) return null;
      points.push(point);
    }
    edges.push({
      id: Number(candidate.id),
      start: Number(candidate.start),
      end: Number(candidate.end),
      length: candidate.length,
      points,
    });
  }
  return { map_id: value.map_id, nodes, edges };
}

export function parseGbpConfig(value: unknown): GbpConfig | null {
  if (
    !isRecord(value)
    || !isFiniteNumber(value.msg_damping)
    || !Number.isInteger(value.internal_iters)
    || !Number.isInteger(value.external_iters)
    || !isFiniteNumber(value.sigma_dynamics)
    || !isFiniteNumber(value.gbp_timestep)
    || !isFiniteNumber(value.d_safe)
    || !isFiniteNumber(value.sigma_interrobot)
    || !isFiniteNumber(value.ir_activation_range)
    || !isFiniteNumber(value.ir_decay_alpha)
    || !isFiniteNumber(value.front_damping)
    || !isFiniteNumber(value.v_min)
    || !isFiniteNumber(value.v_max_default)
    || !isFiniteNumber(value.vb_kappa)
    || !isFiniteNumber(value.vb_margin)
    || !isFiniteNumber(value.vb_max_precision)
    || !isFiniteNumber(value.max_accel)
    || !isFiniteNumber(value.max_jerk)
    || !isFiniteNumber(value.max_speed)
    || !isFiniteNumber(value.init_variance)
    || !isFiniteNumber(value.anchor_precision)
  ) {
    return null;
  }
  return {
    msg_damping: value.msg_damping,
    internal_iters: Number(value.internal_iters),
    external_iters: Number(value.external_iters),
    sigma_dynamics: value.sigma_dynamics,
    gbp_timestep: value.gbp_timestep,
    d_safe: value.d_safe,
    sigma_interrobot: value.sigma_interrobot,
    ir_activation_range: value.ir_activation_range,
    ir_decay_alpha: value.ir_decay_alpha,
    front_damping: value.front_damping,
    v_min: value.v_min,
    v_max_default: value.v_max_default,
    vb_kappa: value.vb_kappa,
    vb_margin: value.vb_margin,
    vb_max_precision: value.vb_max_precision,
    max_accel: value.max_accel,
    max_jerk: value.max_jerk,
    max_speed: value.max_speed,
    init_variance: value.init_variance,
    anchor_precision: value.anchor_precision,
  };
}

export function parseRobotState(value: unknown): RobotState | null {
  if (!isRecord(value) || value.type !== 'state') return null;
  const pos = parsePoint3(value.pos_3d);
  const means = parseNumberArray(value.belief_means);
  const variances = parseNumberArray(value.belief_vars);
  const planned = parseNumberArray(value.planned_edges);
  const factors = parseNumberArray(value.active_factors);
  const timesteps = parseNumberArray(value.active_ir_timesteps);
  const source = value.source === 'Simulated' || value.source === 'Hardware' ? value.source : null;
  if (
    !Number.isInteger(value.robot_id)
    || !Number.isInteger(value.current_edge)
    || !isFiniteNumber(value.position_s)
    || !isFiniteNumber(value.velocity)
    || !pos
    || !source
    || !means
    || !variances
    || !planned
    || !factors
    || !Number.isInteger(value.ir_factor_count)
    || !timesteps
    || !isFiniteNumber(value.raw_gbp_velocity)
    || !isFiniteNumber(value.min_neighbour_dist_3d)
  ) {
    return null;
  }
  return {
    robot_id: Number(value.robot_id),
    current_edge: Number(value.current_edge),
    position_s: value.position_s,
    velocity: value.velocity,
    pos_3d: pos,
    source,
    belief_means: means,
    belief_vars: variances,
    planned_edges: planned,
    active_factors: factors,
    ir_factor_count: Number(value.ir_factor_count),
    active_ir_timesteps: timesteps,
    raw_gbp_velocity: value.raw_gbp_velocity,
    min_neighbour_dist_3d: value.min_neighbour_dist_3d,
  };
}

export function parseCollision(value: unknown): CollisionEvent | null {
  if (
    !isRecord(value)
    || value.type !== 'collision'
    || !Number.isInteger(value.robot_a)
    || !Number.isInteger(value.robot_b)
    || !isFiniteNumber(value.dist)
  ) {
    return null;
  }
  const pos = parsePoint3(value.pos);
  if (!pos) return null;
  const [x, y, z] = pos;
  return {
    robot_a: Number(value.robot_a),
    robot_b: Number(value.robot_b),
    pos: [x, z, -y],
    dist: value.dist,
  };
}

export function parseInspectResponse(value: unknown): InspectResponse | null {
  if (
    !isRecord(value)
    || value.type !== 'inspect_response'
    || !Number.isInteger(value.robot_id)
    || !Number.isInteger(value.variable_k)
    || !isFiniteNumber(value.mean)
    || !isFiniteNumber(value.variance)
    || !Array.isArray(value.factors)
  ) {
    return null;
  }
  const factors: InspectFactor[] = [];
  for (const candidate of value.factors) {
    if (
      !isRecord(candidate)
      || typeof candidate.kind !== 'string'
      || !isFiniteNumber(candidate.msg_eta)
      || !isFiniteNumber(candidate.msg_lambda)
    ) {
      return null;
    }
    factors.push({
      kind: candidate.kind,
      msg_eta: candidate.msg_eta,
      msg_lambda: candidate.msg_lambda,
    });
  }
  return {
    robot_id: Number(value.robot_id),
    variable_k: Number(value.variable_k),
    mean: value.mean,
    variance: value.variance,
    factors,
  };
}
