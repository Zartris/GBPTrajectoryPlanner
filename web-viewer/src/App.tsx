import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import { FleetRenderer } from './renderer';
import { SimulationStore } from './store';
import {
  parseGbpConfig,
  parseViewerMap,
  parseViewerStatus,
  type GbpConfig,
  type LayerKey,
  type LayerVisibility,
  type RobotOrientation,
  type ViewerStatus,
} from './types';

interface ViewerTestHooks {
  ready: () => boolean;
  snapshot: () => ReturnType<SimulationStore['snapshot']>;
  selectRobot: (robotId: number | null) => void;
  orientation: (robotId: number) => RobotOrientation | null;
}

declare global {
  interface Window {
    __gbpViewer?: ViewerTestHooks;
  }
}

const DEFAULT_LAYERS: LayerVisibility = {
  track: true,
  nodes: true,
  robots: true,
  paths: true,
  beliefs: true,
  factors: true,
  grid: true,
};

const LAYER_LABELS: Record<LayerKey, string> = {
  track: 'Track',
  nodes: 'Nodes',
  robots: 'Robots',
  paths: 'Routes',
  beliefs: 'Beliefs',
  factors: 'Factors',
  grid: 'Grid',
};

const LAYER_KEYS = [
  'track',
  'nodes',
  'robots',
  'paths',
  'beliefs',
  'factors',
  'grid',
] satisfies LayerKey[];

interface TuningParameter {
  key: keyof GbpConfig;
  label: string;
  min: number;
  max: number;
  step: number;
  digits: number;
}

interface TuningGroup {
  id: string;
  label: string;
  parameters: TuningParameter[];
}

const TUNING_GROUPS: TuningGroup[] = [
  {
    id: 'solver',
    label: 'Solver',
    parameters: [
      { key: 'msg_damping', label: 'Message damping', min: 0, max: 1, step: 0.01, digits: 2 },
      { key: 'internal_iters', label: 'Internal iterations', min: 1, max: 50, step: 1, digits: 0 },
      { key: 'external_iters', label: 'External iterations', min: 1, max: 50, step: 1, digits: 0 },
      { key: 'gbp_timestep', label: 'Planning timestep', min: 0.02, max: 0.5, step: 0.01, digits: 2 },
      { key: 'init_variance', label: 'Initial variance', min: 1, max: 500, step: 1, digits: 0 },
      { key: 'anchor_precision', label: 'Anchor precision', min: 10, max: 5_000, step: 10, digits: 0 },
    ],
  },
  {
    id: 'factors',
    label: 'Factors',
    parameters: [
      { key: 'sigma_dynamics', label: 'Dynamics sigma', min: 0.05, max: 2, step: 0.01, digits: 2 },
      { key: 'd_safe', label: 'Safe distance', min: 0.2, max: 5, step: 0.05, digits: 2 },
      { key: 'sigma_interrobot', label: 'Inter-robot sigma', min: 0.01, max: 1, step: 0.01, digits: 2 },
      { key: 'ir_activation_range', label: 'Activation range', min: 0.5, max: 10, step: 0.1, digits: 1 },
      { key: 'ir_decay_alpha', label: 'Decay rate', min: 0.1, max: 10, step: 0.1, digits: 1 },
      { key: 'front_damping', label: 'Front damping', min: 0, max: 1, step: 0.01, digits: 2 },
    ],
  },
  {
    id: 'velocity',
    label: 'Velocity bounds',
    parameters: [
      { key: 'v_min', label: 'Minimum velocity', min: -1, max: 1, step: 0.05, digits: 2 },
      { key: 'v_max_default', label: 'Maximum velocity', min: 0.1, max: 5, step: 0.05, digits: 2 },
      { key: 'vb_kappa', label: 'Barrier kappa', min: 0.1, max: 50, step: 0.1, digits: 1 },
      { key: 'vb_margin', label: 'Barrier margin', min: 0.05, max: 2, step: 0.05, digits: 2 },
      { key: 'vb_max_precision', label: 'Maximum precision', min: 1, max: 1_000, step: 1, digits: 0 },
    ],
  },
  {
    id: 'constraints',
    label: 'Constraints',
    parameters: [
      { key: 'max_accel', label: 'Maximum acceleration', min: 0.1, max: 10, step: 0.1, digits: 1 },
      { key: 'max_jerk', label: 'Maximum jerk', min: 0.1, max: 20, step: 0.1, digits: 1 },
      { key: 'max_speed', label: 'Maximum speed', min: 0.1, max: 5, step: 0.05, digits: 2 },
    ],
  },
];

function formatDistance(value: number): string {
  return value > 90 ? '—' : `${value.toFixed(2)} m`;
}

function connectionLabel(connection: ReturnType<SimulationStore['snapshot']>['connection']): string {
  switch (connection.kind) {
    case 'connecting':
      return 'Connecting';
    case 'online':
      return 'Connected';
    case 'stale':
      return 'Telemetry stale';
    case 'offline':
      return connection.message;
    default: {
      const exhaustive: never = connection;
      return exhaustive;
    }
  }
}

export default function App() {
  const [store] = useState(() => new SimulationStore());
  const version = useSyncExternalStore(store.subscribe, store.getVersion, store.getVersion);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const rendererRef = useRef<FleetRenderer | null>(null);
  const [status, setStatus] = useState<ViewerStatus | null>(null);
  const [layers, setLayers] = useState<LayerVisibility>(DEFAULT_LAYERS);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [follow, setFollow] = useState(false);
  const [pace, setPace] = useState(1);
  const [liveConfig, setLiveConfig] = useState<GbpConfig | null>(null);
  const [defaultConfig, setDefaultConfig] = useState<GbpConfig | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const renderer = new FleetRenderer(canvas, store, {
      onSelect: (robotId) => {
        store.selectRobot(robotId);
        if (robotId === null) {
          setFollow(false);
          rendererRef.current?.setFollow(false);
        }
      },
      onFps: (fps) => store.updateRenderMetrics(fps),
    });
    rendererRef.current = renderer;

    const load = async (): Promise<void> => {
      try {
        const [statusResponse, mapResponse, configResponse, defaultsResponse] = await Promise.all([
          fetch('/api/status', { cache: 'no-store' }),
          fetch('/api/map', { cache: 'no-store' }),
          fetch('/api/config', { cache: 'no-store' }),
          fetch('/api/config/defaults', { cache: 'no-store' }),
        ]);
        if (!statusResponse.ok || !mapResponse.ok || !configResponse.ok || !defaultsResponse.ok) {
          throw new Error(
            `Viewer API returned ${statusResponse.status}/${mapResponse.status}/`
            + `${configResponse.status}/${defaultsResponse.status}`,
          );
        }
        const nextStatus = parseViewerStatus(await statusResponse.json());
        const map = parseViewerMap(await mapResponse.json());
        const config = parseGbpConfig(await configResponse.json());
        const defaults = parseGbpConfig(await defaultsResponse.json());
        if (!nextStatus || !map || !config || !defaults) {
          throw new Error('Viewer API returned an invalid payload');
        }
        setStatus(nextStatus);
        setLiveConfig(config);
        setDefaultConfig(defaults);
        renderer.setMap(map);
        store.connect();
      } catch (error) {
        const message = error instanceof Error ? error.message : 'Viewer API unavailable';
        setLoadError(message);
        store.connect();
      }
    };
    void load();

    window.__gbpViewer = {
      ready: () => store.robots.size > 0 && store.connection.kind === 'online',
      snapshot: () => store.snapshot(),
      selectRobot: (robotId) => store.selectRobot(robotId),
      orientation: (robotId) => renderer.robotOrientation(robotId),
    };

    return () => {
      delete window.__gbpViewer;
      store.disconnect();
      renderer.dispose();
      rendererRef.current = null;
    };
  }, [store]);

  useEffect(() => {
    rendererRef.current?.setLayers(layers);
  }, [layers]);

  useEffect(() => {
    rendererRef.current?.setFollow(follow);
  }, [follow]);

  const telemetry = store.snapshot();
  void version;
  const robots = [...store.robots.values()].sort((left, right) => left.robot_id - right.robot_id);
  const selected = telemetry.selectedRobot === null
    ? null
    : store.robots.get(telemetry.selectedRobot) ?? null;
  const connected = telemetry.connection.kind === 'online';
  const ready = connected && robots.length > 0 && !loadError;
  const selectedOrientation = selected
    ? rendererRef.current?.robotOrientation(selected.robot_id) ?? null
    : null;

  const toggleLayer = (key: LayerKey): void => {
    setLayers((current) => ({ ...current, [key]: !current[key] }));
  };

  const chooseRobot = (robotId: number): void => {
    store.selectRobot(robotId);
  };

  const updateParameter = (key: keyof GbpConfig, value: number): void => {
    if (!liveConfig) return;
    const next = { ...liveConfig, [key]: value };
    if (next.v_min >= next.v_max_default) return;
    if (store.setParams(next)) setLiveConfig(next);
  };

  const resetParameters = (): void => {
    if (!defaultConfig) return;
    if (store.setParams(defaultConfig)) setLiveConfig({ ...defaultConfig });
  };

  return (
    <div className="shell" data-testid="viewer-root" data-ready={ready ? 'true' : 'false'}>
      <header className="topbar">
        <div className="wordmark" aria-label="GBP Fleet viewer">
          <span className="brand-glyph" aria-hidden="true">V</span>
          <span>VALHALL</span>
          <span className="accent">GBP FLEET</span>
        </div>
        <div className="run-id" data-testid="scenario-status">
          <span className={`connection-dot ${telemetry.connection.kind}`} />
          <strong>{status?.scenario ?? 'Loading scenario'}</strong>
          <span>{robots.length}/{status?.robot_count ?? 0} robots</span>
        </div>
        <div className="topbar-spacer" />
        <div className="performance" data-testid="performance">
          <span>{telemetry.metrics.fps || 0} fps</span>
          <span>{telemetry.metrics.messageRate.toFixed(0)} msg/s</span>
        </div>
        <label className="pace-control">
          Pace
          <input
            type="range"
            aria-label="Simulation pace"
            data-testid="simulation-pace"
            min="0.1"
            max="10"
            step="0.1"
            value={pace}
            onChange={(event) => {
              const next = Number(event.target.value);
              setPace(next);
              store.setTimescale(next);
            }}
          />
          <output data-testid="simulation-pace-value">{pace.toFixed(1)}x</output>
        </label>
        <button
          className="step-button"
          type="button"
          data-testid="simulation-step"
          aria-label="Step simulation once"
          disabled={!connected || !telemetry.paused}
          onClick={() => store.step()}
        >
          Step
        </button>
        <button
          className={`primary ${telemetry.paused ? 'resume' : ''}`}
          type="button"
          data-testid="pause-resume"
          aria-label={telemetry.paused ? 'Resume simulation' : 'Pause simulation'}
          disabled={!connected}
          onClick={() => store.togglePause()}
        >
          <span aria-hidden="true">{telemetry.paused ? '▶' : 'Ⅱ'}</span>
          {telemetry.paused ? 'Resume' : 'Pause'}
        </button>
        <div className="connection" data-testid="connection-health" aria-live="polite">
          {connectionLabel(telemetry.connection)}
        </div>
      </header>

      <main className="stage">
        <canvas ref={canvasRef} data-testid="fleet-canvas" aria-label="Three dimensional fleet map" />

        <aside className="viewer-panel fleet-panel" aria-label="Fleet roster">
          <div className="panel-heading">
            <div>
              <span className="eyebrow">Live fleet</span>
              <h1>Robot roster</h1>
            </div>
            <span className="badge">{robots.length}</span>
          </div>
          <div className="robot-list">
            {robots.length === 0 && (
              <p className="empty-state">Waiting for production telemetry...</p>
            )}
            {robots.map((robot) => (
              <button
                key={robot.robot_id}
                type="button"
                className={`robot-row ${selected?.robot_id === robot.robot_id ? 'selected' : ''}`}
                data-testid={`robot-select-${robot.robot_id}`}
                aria-pressed={selected?.robot_id === robot.robot_id}
                aria-label={`Select robot ${robot.robot_id}`}
                onClick={() => chooseRobot(robot.robot_id)}
              >
                <span className={`robot-swatch robot-${robot.robot_id % 6}`} />
                <span className="robot-row-copy">
                  <strong>Robot {robot.robot_id}</strong>
                  <small>{robot.source} · edge {robot.current_edge}</small>
                </span>
                <span className="robot-velocity">{robot.velocity.toFixed(2)}<small>m/s</small></span>
              </button>
            ))}
          </div>
        </aside>

        <aside className="viewer-panel layers-panel" aria-label="View layers">
          <span className="eyebrow">View layers</span>
          <div className="layer-list">
            {LAYER_KEYS.map((key) => (
              <button
                key={key}
                type="button"
                className={layers[key] ? 'active' : ''}
                data-testid={`layer-${key}`}
                aria-label={`${layers[key] ? 'Hide' : 'Show'} ${LAYER_LABELS[key]} layer`}
                aria-pressed={layers[key]}
                onClick={() => toggleLayer(key)}
              >
                <span className="layer-check" aria-hidden="true" />
                {LAYER_LABELS[key]}
              </button>
            ))}
          </div>
          <div className="camera-controls" aria-label="Camera controls">
            <button
              type="button"
              data-testid="camera-perspective"
              onClick={() => {
                setFollow(false);
                rendererRef.current?.setCameraPreset('perspective');
              }}
            >
              3D
            </button>
            <button
              type="button"
              data-testid="camera-top"
              onClick={() => {
                setFollow(false);
                rendererRef.current?.setCameraPreset('top');
              }}
            >
              Top
            </button>
            <button
              type="button"
              className={follow ? 'active' : ''}
              data-testid="camera-follow"
              aria-pressed={follow}
              disabled={!selected}
              onClick={() => setFollow((current) => !current)}
            >
              Follow
            </button>
            <button type="button" data-testid="camera-reset" onClick={() => {
              setFollow(false);
              rendererRef.current?.resetCamera();
            }}>
              Reset
            </button>
          </div>
        </aside>

        <aside className="viewer-panel tuning-panel" data-testid="tuning-panel" aria-label="GBP live tuning">
          <div className="panel-heading">
            <div>
              <span className="eyebrow">Live tuning</span>
              <h2>GBP parameters</h2>
            </div>
            <button
              type="button"
              className="reset-button"
              data-testid="reset-defaults"
              disabled={!connected || !defaultConfig}
              onClick={resetParameters}
            >
              Reset to Defaults
            </button>
          </div>
          {liveConfig ? TUNING_GROUPS.map((group) => (
            <section
              className="tuning-group"
              data-testid={`tuning-group-${group.id}`}
              key={group.id}
            >
              <h3>{group.label}</h3>
              {group.parameters.map((parameter) => {
                const value = liveConfig[parameter.key];
                return (
                  <label className="tuning-parameter" key={parameter.key}>
                    <span>{parameter.label}</span>
                    <output data-testid={`tuning-value-${parameter.key}`}>
                      {value.toFixed(parameter.digits)}
                    </output>
                    <input
                      type="range"
                      aria-label={parameter.label}
                      data-testid={`tuning-${parameter.key}`}
                      min={Math.min(parameter.min, value)}
                      max={Math.max(parameter.max, value)}
                      step={parameter.step}
                      value={value}
                      disabled={!connected}
                      onChange={(event) => updateParameter(parameter.key, Number(event.target.value))}
                    />
                  </label>
                );
              })}
            </section>
          )) : (
            <p className="empty-state">Waiting for simulator config...</p>
          )}
        </aside>

        {selected && (
          <aside className="viewer-panel inspector-panel" data-testid={`robot-panel-${selected.robot_id}`}>
            <div className="panel-heading">
              <div>
                <span className="eyebrow">Selected robot</span>
                <h2>Robot {selected.robot_id}</h2>
              </div>
              <button
                className="icon-button"
                type="button"
                aria-label="Close robot inspector"
                onClick={() => store.selectRobot(null)}
              >
                ×
              </button>
            </div>
            <dl className="telemetry-grid">
              <div><dt>Commanded</dt><dd>{selected.velocity.toFixed(3)} m/s</dd></div>
              <div><dt>GBP raw</dt><dd>{selected.raw_gbp_velocity.toFixed(3)} m/s</dd></div>
              <div><dt>Route position</dt><dd>{selected.position_s.toFixed(3)} m</dd></div>
              <div><dt>Neighbour</dt><dd>{formatDistance(selected.min_neighbour_dist_3d)}</dd></div>
              <div><dt>IR factors</dt><dd>{selected.ir_factor_count}</dd></div>
              <div><dt>Current edge</dt><dd>{selected.current_edge}</dd></div>
              <div><dt>Pitch</dt><dd data-testid="robot-pitch">{selectedOrientation?.pitch.toFixed(1) ?? '—'}°</dd></div>
              <div><dt>Yaw</dt><dd data-testid="robot-yaw">{selectedOrientation?.yaw.toFixed(1) ?? '—'}°</dd></div>
              <div><dt>Roll</dt><dd data-testid="robot-roll">{selectedOrientation?.roll.toFixed(1) ?? '—'}°</dd></div>
            </dl>
            <div className="belief-meter">
              <span>Route horizon</span>
              <strong>{selected.belief_means.length} variables</strong>
              <div>{selected.belief_vars.slice(0, 12).map((variance, index) => (
                <i
                  key={`${selected.robot_id}-${index}`}
                  style={{ height: `${Math.max(3, Math.min(18, Math.sqrt(variance) * 90))}px` }}
                />
              ))}</div>
            </div>
            <button
              type="button"
              className="inspect-button"
              data-testid={`inspect-robot-${selected.robot_id}`}
              onClick={() => store.inspectRobot(selected.robot_id)}
            >
              Inspect variable k=0
            </button>
            {telemetry.inspect?.robot_id === selected.robot_id && (
              <div className="inspect-result" data-testid="inspect-result">
                <span>mean {telemetry.inspect.mean.toFixed(3)}</span>
                <span>variance {telemetry.inspect.variance.toFixed(4)}</span>
                <span>{telemetry.inspect.factors.length} factors</span>
              </div>
            )}
          </aside>
        )}

        <div className="map-caption" aria-live="polite">
          <span className="map-name">{status?.map_id ?? 'Map'}</span>
          <span>Drag to orbit</span>
          <span>Right drag to pan</span>
          <span>Scroll to zoom</span>
        </div>

        {loadError && <div className="error-banner" role="alert">{loadError}</div>}
        <pre className="machine-telemetry" data-testid="telemetry-json">
          {JSON.stringify(telemetry, null, 2)}
        </pre>
        <span className="viewer-ready" data-testid="viewer-ready">
          {ready ? 'ready' : 'loading'}
        </span>
      </main>
    </div>
  );
}
