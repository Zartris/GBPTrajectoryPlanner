import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import { FleetRenderer, type CameraMode, type CameraSnapshot } from './renderer';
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
  camera: () => CameraSnapshot;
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

function isFormControl(target: EventTarget | null): boolean {
  return target instanceof HTMLElement
    && target.closest(
      'input, textarea, select, button, option, [contenteditable]:not([contenteditable="false"]), [role="textbox"]',
    ) !== null;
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
  const [cameraMode, setCameraMode] = useState<CameraMode>('orbit');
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
      camera: () => renderer.cameraSnapshot(),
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

  const changeCameraMode = (mode: CameraMode): void => {
    if (mode === 'pan') {
      setFollow(false);
      rendererRef.current?.setFollow(false);
    }
    setCameraMode(mode);
    rendererRef.current?.setCameraMode(mode);
  };

  const toggleCameraMode = (): void => {
    changeCameraMode(cameraMode === 'orbit' ? 'pan' : 'orbit');
  };

  const resetCamera = (): void => {
    setFollow(false);
    setCameraMode('orbit');
    rendererRef.current?.resetCamera();
  };

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent): void => {
      if (
        event.defaultPrevented
        || event.altKey
        || event.ctrlKey
        || event.metaKey
        || isFormControl(event.target)
      ) {
        return;
      }

      const key = event.key.toLowerCase();
      const direction: Record<string, [number, number]> = {
        w: [0, 1],
        arrowup: [0, 1],
        a: [-1, 0],
        arrowleft: [-1, 0],
        s: [0, -1],
        arrowdown: [0, -1],
        d: [1, 0],
        arrowright: [1, 0],
      };
      const pan = direction[key];
      if (pan) {
        if (cameraMode !== 'pan') return;
        event.preventDefault();
        setFollow(false);
        rendererRef.current?.setFollow(false);
        rendererRef.current?.panCamera(...pan);
        return;
      }

      if (key === 'c') {
        event.preventDefault();
        if (!event.repeat) toggleCameraMode();
        return;
      }

      if (key === 'tab') {
        const robotIds = [...store.robots.keys()].sort((left, right) => left - right);
        if (robotIds.length === 0 || event.repeat) return;
        event.preventDefault();
        const currentIndex = store.selectedRobot === null
          ? -1
          : robotIds.indexOf(store.selectedRobot);
        const step = event.shiftKey ? -1 : 1;
        const nextIndex = currentIndex < 0
          ? (step > 0 ? 0 : robotIds.length - 1)
          : (currentIndex + step + robotIds.length) % robotIds.length;
        const nextRobotId = robotIds[nextIndex];
        if (nextRobotId === undefined) return;
        store.selectRobot(nextRobotId);
        setFollow(true);
        rendererRef.current?.setFollow(true);
        return;
      }

      if (key === 'escape' && follow) {
        event.preventDefault();
        setFollow(false);
        rendererRef.current?.setFollow(false);
        return;
      }

      if (key === 'r') {
        event.preventDefault();
        if (!event.repeat) resetCamera();
      }
    };

    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [cameraMode, follow, store]);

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
        <canvas
          ref={canvasRef}
          tabIndex={0}
          data-testid="fleet-canvas"
          data-camera-mode={cameraMode}
          data-following={follow ? 'true' : 'false'}
          aria-label="Three dimensional fleet map"
        />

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
              className={cameraMode === 'pan' ? 'active' : ''}
              data-testid="camera-mode"
              aria-label={`Camera input mode: ${cameraMode}. Toggle orbit and pan.`}
              aria-pressed={cameraMode === 'pan'}
              onClick={toggleCameraMode}
            >
              {cameraMode === 'orbit' ? 'Orbit' : 'Pan'}
            </button>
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
              resetCamera();
            }}>
              Reset
            </button>
          </div>
          <div className="keyboard-help" data-testid="camera-keyboard-help" aria-label="Camera keyboard controls">
            <span><kbd>C</kbd> orbit / pan</span>
            <span><kbd>WASD</kbd> <kbd>Arrows</kbd> pan</span>
            <span><kbd>Tab</kbd> follow robots</span>
            <span><kbd>Esc</kbd> exit follow</span>
            <span><kbd>R</kbd> reset camera</span>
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
                onClick={() => {
                  setFollow(false);
                  rendererRef.current?.setFollow(false);
                  store.selectRobot(null);
                }}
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
          <span data-testid="camera-mouse-primary">
            {cameraMode === 'orbit' ? 'Drag to orbit' : 'Drag to pan'}
          </span>
          <span data-testid="camera-mouse-secondary">
            {cameraMode === 'orbit' ? 'Right drag to pan' : 'Right drag to orbit'}
          </span>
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
