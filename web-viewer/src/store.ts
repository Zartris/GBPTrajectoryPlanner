import {
  parseCollision,
  parseInspectResponse,
  parseRobotState,
  type CollisionEvent,
  type ConnectionState,
  type InspectResponse,
  type RobotState,
  type SimulationCommand,
  type TelemetryEvent,
  type ViewerLogEntry,
  type ViewerLogLevel,
  type ViewerLogSource,
} from './types';

interface StoreMetrics {
  messageRate: number;
  fps: number;
  lastFrameAt: number | null;
}

export interface ViewerTelemetry {
  connection: ConnectionState;
  paused: boolean;
  selectedRobot: number | null;
  robots: RobotState[];
  metrics: StoreMetrics;
  collisions: CollisionEvent[];
  inspect: InspectResponse | null;
  logs: ViewerLogEntry[];
}

export class SimulationStore {
  readonly robots = new Map<number, RobotState>();
  readonly collisions: CollisionEvent[] = [];
  connection: ConnectionState = { kind: 'connecting' };
  paused = false;
  selectedRobot: number | null = null;
  inspect: InspectResponse | null = null;
  metrics: StoreMetrics = { messageRate: 0, fps: 0, lastFrameAt: null };

  private socket: WebSocket | null = null;
  private reconnecting = true;
  private reconnectTimer: number | null = null;
  private staleTimer: number | null = null;
  private messagesInWindow = 0;
  private rateWindowStarted = performance.now();
  private version = 0;
  private readonly listeners = new Set<() => void>();
  private readonly telemetryListeners = new Set<(event: TelemetryEvent) => void>();
  private readonly connectedRobots = new Set<number>();
  private readonly lastProximityAt = new Map<string, number>();
  private safetyDistance: number | null = null;
  private nextLogId = 1;
  private readonly logEntries: ViewerLogEntry[] = [];

  connect(): void {
    this.reconnecting = true;
    this.closeSocket();
    this.notifyDisconnections();
    this.connection = { kind: 'connecting' };
    this.emit();
    const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const socket = new WebSocket(`${protocol}//${location.host}/ws`);
    this.socket = socket;
    socket.addEventListener('open', () => {
      if (this.socket !== socket) return;
      this.connection = { kind: 'online' };
      this.startHealthTimers();
      this.emit();
    });
    socket.addEventListener('message', (event) => {
      if (this.socket === socket) this.onMessage(event.data);
    });
    socket.addEventListener('close', () => {
      this.handleSocketLoss(socket, 'WebSocket closed');
    });
    socket.addEventListener('error', () => {
      this.handleSocketLoss(socket, 'WebSocket unavailable');
    });
  }

  disconnect(): void {
    this.reconnecting = false;
    if (this.reconnectTimer !== null) window.clearTimeout(this.reconnectTimer);
    if (this.staleTimer !== null) window.clearInterval(this.staleTimer);
    this.reconnectTimer = null;
    this.staleTimer = null;
    this.closeSocket();
    this.connection = { kind: 'offline', message: 'WebSocket disconnected' };
    this.notifyDisconnections();
  }

  send(command: SimulationCommand): boolean {
    if (this.socket?.readyState !== WebSocket.OPEN) return false;
    this.socket.send(JSON.stringify(command));
    return true;
  }

  togglePause(): void {
    const next = !this.paused;
    if (this.send(next ? { command: 'pause' } : { command: 'resume' })) {
      this.paused = next;
      this.emit();
    }
  }

  setTimescale(scale: number): void {
    if (this.send({ command: 'set_timescale', scale })) this.emit();
  }

  setSafetyDistance(distance: number): void {
    if (!Number.isFinite(distance) || distance <= 0) {
      throw new Error(`Invalid safety distance: ${distance}`);
    }
    this.safetyDistance = distance;
  }

  inspectRobot(robotId: number): void {
    this.inspect = null;
    this.send({ command: 'inspect', robot_id: robotId, variable_k: 0 });
    this.emit();
  }

  selectRobot(robotId: number | null): void {
    if (robotId !== null && !this.robots.has(robotId)) return;
    this.selectedRobot = robotId;
    this.emit();
  }

  updateRenderMetrics(fps: number): void {
    this.metrics.fps = fps;
    this.emit();
  }

  appendLog(
    source: ViewerLogSource,
    level: ViewerLogLevel,
    message: string,
    details?: unknown,
  ): void {
    const entry: ViewerLogEntry = {
      id: this.nextLogId,
      timestamp: Date.now(),
      level,
      source,
      message,
    };
    this.nextLogId += 1;
    if (details !== undefined) entry.details = details;
    this.logEntries.push(entry);
    if (this.logEntries.length > 500) this.logEntries.splice(0, this.logEntries.length - 500);
    this.emit();
  }

  clearLogs(): void {
    this.logEntries.splice(0);
    this.emit();
  }

  snapshot(): ViewerTelemetry {
    return {
      connection: this.connection,
      paused: this.paused,
      selectedRobot: this.selectedRobot,
      robots: [...this.robots.values()],
      metrics: this.metrics,
      collisions: [...this.collisions],
      inspect: this.inspect,
      logs: [...this.logEntries],
    };
  }

  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  getVersion = (): number => this.version;

  subscribeTelemetry = (listener: (event: TelemetryEvent) => void): (() => void) => {
    this.telemetryListeners.add(listener);
    return () => this.telemetryListeners.delete(listener);
  };

  private onMessage(data: unknown): void {
    if (typeof data !== 'string') return;
    let raw: unknown;
    try {
      raw = JSON.parse(data);
    } catch {
      this.connection = { kind: 'offline', message: 'Invalid WebSocket message' };
      this.emit();
      return;
    }

    const robot = parseRobotState(raw);
    if (robot) {
      this.updateRobot(robot);
      this.messagesInWindow += 1;
      this.metrics.lastFrameAt = performance.now();
      this.connection = { kind: 'online' };
      this.updateMessageRate();
      this.emitThrottled();
      return;
    }

    const collision = parseCollision(raw);
    if (collision) {
      this.collisions.push(collision);
      if (this.collisions.length > 12) this.collisions.shift();
      this.emit();
      return;
    }

    const inspect = parseInspectResponse(raw);
    if (inspect) {
      this.inspect = inspect;
      this.emit();
    }
  }

  private startHealthTimers(): void {
    if (this.staleTimer !== null) window.clearInterval(this.staleTimer);
    this.staleTimer = window.setInterval(() => {
      const last = this.metrics.lastFrameAt;
      if (last !== null && performance.now() - last > 2_500 && !this.paused) {
        this.connection = { kind: 'stale' };
        this.emit();
      }
    }, 1_000);
  }

  private updateMessageRate(): void {
    const now = performance.now();
    const elapsed = now - this.rateWindowStarted;
    if (elapsed < 1_000) return;
    this.metrics.messageRate = this.messagesInWindow * 1_000 / elapsed;
    this.messagesInWindow = 0;
    this.rateWindowStarted = now;
  }

  private lastEmit = 0;

  private updateRobot(robot: RobotState): void {
    const previous = this.robots.get(robot.robot_id);
    if (!this.connectedRobots.has(robot.robot_id)) {
      this.connectedRobots.add(robot.robot_id);
      this.notifyTelemetry({ type: 'state', change: 'connected', robotId: robot.robot_id });
    } else if (previous) {
      if (previous.current_edge !== robot.current_edge) {
        this.notifyTelemetry({
          type: 'state',
          change: 'edge',
          robotId: robot.robot_id,
          from: previous.current_edge,
          to: robot.current_edge,
        });
      }
      if (previous.ir_factor_count !== robot.ir_factor_count) {
        this.notifyTelemetry({
          type: 'state',
          change: 'factors',
          robotId: robot.robot_id,
          from: previous.ir_factor_count,
          to: robot.ir_factor_count,
        });
      }
      if (
        this.safetyDistance !== null
        && previous.min_neighbour_dist_3d > this.safetyDistance
        && robot.min_neighbour_dist_3d <= this.safetyDistance
      ) {
        this.notifyTelemetry({
          type: 'state',
          change: 'near-collision',
          robotId: robot.robot_id,
          distance: robot.min_neighbour_dist_3d,
        });
      }
    }
    this.robots.set(robot.robot_id, robot);
    this.detectProximity();
  }

  private detectProximity(): void {
    const safetyDistance = this.safetyDistance;
    if (safetyDistance === null) return;
    const now = performance.now();
    const robots = [...this.robots.values()].sort((left, right) => left.robot_id - right.robot_id);
    for (let leftIndex = 0; leftIndex < robots.length; leftIndex += 1) {
      const left = robots[leftIndex];
      if (!left) continue;
      for (let rightIndex = leftIndex + 1; rightIndex < robots.length; rightIndex += 1) {
        const right = robots[rightIndex];
        if (!right) continue;
        const distance = Math.hypot(
          left.pos_3d[0] - right.pos_3d[0],
          left.pos_3d[1] - right.pos_3d[1],
          left.pos_3d[2] - right.pos_3d[2],
        );
        if (distance > safetyDistance) continue;
        const pair = `${left.robot_id}:${right.robot_id}`;
        const last = this.lastProximityAt.get(pair) ?? -Infinity;
        if (now - last < 1_000) continue;
        this.lastProximityAt.set(pair, now);
        this.notifyTelemetry({
          type: 'proximity',
          robotA: left.robot_id,
          robotB: right.robot_id,
          distance,
          dSafe: safetyDistance,
          positionA: left.pos_3d,
          positionB: right.pos_3d,
        });
      }
    }
  }

  private notifyDisconnections(): void {
    for (const robotId of this.connectedRobots) {
      this.notifyTelemetry({ type: 'state', change: 'disconnected', robotId });
    }
    this.connectedRobots.clear();
    this.robots.clear();
    this.selectedRobot = null;
    this.inspect = null;
    this.lastProximityAt.clear();
    this.messagesInWindow = 0;
    this.rateWindowStarted = performance.now();
    this.metrics.messageRate = 0;
    this.metrics.lastFrameAt = null;
    this.emit();
  }

  private notifyTelemetry(event: TelemetryEvent): void {
    for (const listener of this.telemetryListeners) listener(event);
  }

  private emitThrottled(): void {
    const now = performance.now();
    if (now - this.lastEmit < 100) return;
    this.lastEmit = now;
    this.emit();
  }

  private emit(): void {
    this.version += 1;
    for (const listener of this.listeners) listener();
  }

  private scheduleReconnect(message: string): void {
    this.closeSocket();
    if (!this.reconnecting) return;
    if (this.reconnectTimer !== null) return;
    this.connection = { kind: 'offline', message };
    this.emit();
    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null;
      this.connect();
    }, 1_500);
  }

  private closeSocket(): void {
    const socket = this.socket;
    this.socket = null;
    if (socket && socket.readyState < WebSocket.CLOSING) socket.close();
  }

  private handleSocketLoss(socket: WebSocket, message: string): void {
    if (this.socket !== socket) return;
    this.socket = null;
    if (socket.readyState < WebSocket.CLOSING) socket.close();
    this.notifyDisconnections();
    this.scheduleReconnect(message);
  }
}
