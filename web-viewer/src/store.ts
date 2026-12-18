import {
  parseCollision,
  parseInspectResponse,
  parseRobotState,
  type CollisionEvent,
  type ConnectionState,
  type GbpConfig,
  type InspectResponse,
  type RobotState,
  type SimulationCommand,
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

  connect(): void {
    this.reconnecting = true;
    this.closeSocket();
    this.connection = { kind: 'connecting' };
    this.emit();
    const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const socket = new WebSocket(`${protocol}//${location.host}/ws`);
    this.socket = socket;
    socket.addEventListener('open', () => {
      this.connection = { kind: 'online' };
      this.startHealthTimers();
      this.emit();
    });
    socket.addEventListener('message', (event) => this.onMessage(event.data));
    socket.addEventListener('close', () => this.scheduleReconnect('WebSocket closed'));
    socket.addEventListener('error', () => this.scheduleReconnect('WebSocket unavailable'));
  }

  disconnect(): void {
    this.reconnecting = false;
    if (this.reconnectTimer !== null) window.clearTimeout(this.reconnectTimer);
    if (this.staleTimer !== null) window.clearInterval(this.staleTimer);
    this.reconnectTimer = null;
    this.staleTimer = null;
    this.closeSocket();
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

  step(ticks = 1): boolean {
    if (!this.paused) return false;
    return this.send({ command: 'step', ticks });
  }

  setTimescale(scale: number): void {
    if (this.send({ command: 'set_timescale', scale })) this.emit();
  }

  setParams(params: GbpConfig): boolean {
    return this.send({ command: 'set_params', params });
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

  snapshot(): ViewerTelemetry {
    return {
      connection: this.connection,
      paused: this.paused,
      selectedRobot: this.selectedRobot,
      robots: [...this.robots.values()],
      metrics: this.metrics,
      collisions: [...this.collisions],
      inspect: this.inspect,
    };
  }

  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  getVersion = (): number => this.version;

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
      this.robots.set(robot.robot_id, robot);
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
    if (this.socket && this.socket.readyState < WebSocket.CLOSING) this.socket.close();
    this.socket = null;
  }
}
