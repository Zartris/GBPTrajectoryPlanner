import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import { FleetRenderer } from './renderer';
import { SimulationStore } from './store';
import {
  parseViewerMap,
  parseViewerStatus,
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

function formatDistance(value: number): string {
  return value > 90 ? '—' : `${value.toFixed(2)} m`;
}

function formatIds(values: number[]): string {
  return values.length > 0 ? values.join(', ') : 'none';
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
        const [statusResponse, mapResponse] = await Promise.all([
          fetch('/api/status', { cache: 'no-store' }),
          fetch('/api/map', { cache: 'no-store' }),
        ]);
        if (!statusResponse.ok || !mapResponse.ok) {
          throw new Error(`Viewer API returned ${statusResponse.status}/${mapResponse.status}`);
        }
        const nextStatus = parseViewerStatus(await statusResponse.json());
        const map = parseViewerMap(await mapResponse.json());
        if (!nextStatus || !map) throw new Error('Viewer API returned an invalid payload');
        setStatus(nextStatus);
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
          <select
            aria-label="Simulation pace"
            data-testid="simulation-pace"
            value={pace}
            onChange={(event) => {
              const next = Number(event.target.value);
              setPace(next);
              store.setTimescale(next);
            }}
          >
            <option value={0.25}>0.25x</option>
            <option value={0.5}>0.5x</option>
            <option value={1}>1x</option>
            <option value={2}>2x</option>
            <option value={4}>4x</option>
          </select>
        </label>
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
              <div><dt>Source</dt><dd data-testid="robot-source">{selected.source}</dd></div>
              <div><dt>Commanded velocity</dt><dd data-testid="robot-commanded-velocity">{selected.velocity.toFixed(3)} m/s</dd></div>
              <div><dt>GBP raw velocity</dt><dd data-testid="robot-raw-velocity">{selected.raw_gbp_velocity.toFixed(3)} m/s</dd></div>
              <div><dt>Route position</dt><dd data-testid="robot-route-position">{selected.position_s.toFixed(3)} m</dd></div>
              <div><dt>Current edge</dt><dd data-testid="robot-current-edge">{selected.current_edge}</dd></div>
              <div><dt>Neighbour distance</dt><dd data-testid="robot-neighbour-distance">{formatDistance(selected.min_neighbour_dist_3d)}</dd></div>
              <div><dt>Active neighbour IDs</dt><dd data-testid="robot-active-neighbours">{formatIds(selected.active_factors)}</dd></div>
              <div><dt>IR factor count</dt><dd data-testid="robot-ir-count">{selected.ir_factor_count}</dd></div>
              <div><dt>Active IR timesteps</dt><dd data-testid="robot-ir-timesteps">{formatIds(selected.active_ir_timesteps)}</dd></div>
              <div><dt>Planned edge IDs</dt><dd data-testid="robot-planned-edges">{formatIds(selected.planned_edges)}</dd></div>
              <div><dt>Pitch</dt><dd data-testid="robot-pitch">{selectedOrientation?.pitch.toFixed(1) ?? '—'}°</dd></div>
              <div><dt>Yaw</dt><dd data-testid="robot-yaw">{selectedOrientation?.yaw.toFixed(1) ?? '—'}°</dd></div>
              <div><dt>Roll</dt><dd data-testid="robot-roll">{selectedOrientation?.roll.toFixed(1) ?? '—'}°</dd></div>
            </dl>
            <section className="inspector-section" aria-labelledby="belief-heading">
              <div className="inspector-section-heading">
                <h3 id="belief-heading">Belief horizon</h3>
                <span>{selected.belief_means.length} variables</span>
              </div>
              <div className="diagnostic-table-wrap" data-testid="robot-beliefs">
                <table className="diagnostic-table">
                  <thead>
                    <tr><th>k</th><th>Mean</th><th>Variance</th></tr>
                  </thead>
                  <tbody>
                    {selected.belief_means.map((mean, index) => (
                      <tr key={`${selected.robot_id}-${index}`} data-testid={`robot-belief-${index}`}>
                        <td>{index}</td>
                        <td data-testid={`robot-belief-mean-${index}`}>{mean.toFixed(3)}</td>
                        <td data-testid={`robot-belief-variance-${index}`}>
                          {selected.belief_vars[index]?.toFixed(6) ?? '—'}
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </section>
            <button
              type="button"
              className="inspect-button"
              data-testid={`inspect-robot-${selected.robot_id}`}
              onClick={() => store.inspectRobot(selected.robot_id)}
            >
              Inspect variable k=0
            </button>
            {telemetry.inspect?.robot_id === selected.robot_id && (
              <section className="inspect-result" data-testid="inspect-result" aria-labelledby="inspect-heading">
                <div className="inspector-section-heading">
                  <h3 id="inspect-heading">Inspect response</h3>
                  <span>{telemetry.inspect.factors.length} factor summaries</span>
                </div>
                <dl className="inspect-summary">
                  <div><dt>Robot</dt><dd data-testid="inspect-robot-id">{telemetry.inspect.robot_id}</dd></div>
                  <div><dt>Variable k</dt><dd data-testid="inspect-variable-k">{telemetry.inspect.variable_k}</dd></div>
                  <div><dt>Mean</dt><dd data-testid="inspect-mean">{telemetry.inspect.mean.toFixed(3)}</dd></div>
                  <div><dt>Variance</dt><dd data-testid="inspect-variance">{telemetry.inspect.variance.toFixed(6)}</dd></div>
                  <div><dt>Eta</dt><dd data-testid="inspect-eta">{telemetry.inspect.eta.toFixed(6)}</dd></div>
                  <div><dt>Lambda</dt><dd data-testid="inspect-lambda">{telemetry.inspect.lambda.toFixed(6)}</dd></div>
                  <div><dt>Connected</dt><dd data-testid="inspect-connected-count">{telemetry.inspect.num_connected_factors}</dd></div>
                </dl>
                <div className="diagnostic-table-wrap" data-testid="inspect-factors">
                  <table className="diagnostic-table factor-table">
                    <thead>
                      <tr><th>#</th><th>Kind</th><th>Message eta</th><th>Message lambda</th></tr>
                    </thead>
                    <tbody>
                      {telemetry.inspect.factors.map((factor, index) => (
                        <tr key={`${factor.kind}-${index}`} data-testid={`inspect-factor-${index}`}>
                          <td>{index}</td>
                          <td data-testid={`inspect-factor-kind-${index}`}>{factor.kind}</td>
                          <td data-testid={`inspect-factor-eta-${index}`}>{factor.msg_eta.toFixed(6)}</td>
                          <td data-testid={`inspect-factor-lambda-${index}`}>{factor.msg_lambda.toFixed(6)}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              </section>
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
