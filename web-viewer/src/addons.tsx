import { useCallback, useEffect, useRef, useState, useSyncExternalStore } from 'react';
import type { SimulationStore } from './store';
import type { RobotState, TelemetryEvent, ViewerLogLevel } from './types';

const SETTINGS_KEY = 'gbp-viewer-addons-v1';
const DEBUG_MONITOR_INTERVAL_MIN_SECS = 0.5;
const DEBUG_MONITOR_INTERVAL_MAX_SECS = 30;
const DEFAULT_DEBUG_MONITOR_INTERVAL_SECS = 2;

interface AddonSettings {
  screenshot: {
    filename: string;
    delaySecs: number;
  };
  debugMonitor: {
    enabled: boolean;
    intervalSecs: number;
    proximityThreshold: number;
  };
  proximityScreenshot: {
    enabled: boolean;
    filenamePrefix: string;
    cooldownSecs: number;
  };
  stateChangeLogger: {
    enabled: boolean;
  };
}

interface AddonPanelProps {
  store: SimulationStore;
  capturePng: () => Promise<Blob>;
}

interface LoadedSettings {
  settings: AddonSettings;
  error: string | null;
}

function defaultSettings(): AddonSettings {
  return {
    screenshot: {
      filename: 'gbp-viewer.png',
      delaySecs: 3,
    },
    debugMonitor: {
      enabled: false,
      intervalSecs: DEFAULT_DEBUG_MONITOR_INTERVAL_SECS,
      proximityThreshold: 1.5,
    },
    proximityScreenshot: {
      enabled: false,
      filenamePrefix: 'proximity',
      cooldownSecs: 0.5,
    },
    stateChangeLogger: {
      enabled: false,
    },
  };
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null;
}

function boundedNumber(value: unknown, fallback: number, min: number, max: number): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) return fallback;
  return Math.min(max, Math.max(min, value));
}

function stringSetting(value: unknown, fallback: string): string {
  return typeof value === 'string' && value.trim() ? value : fallback;
}

function parseSettings(value: unknown): AddonSettings {
  const defaults = defaultSettings();
  if (!isRecord(value)) throw new Error('Saved addon settings are not an object');
  const screenshot = isRecord(value.screenshot) ? value.screenshot : {};
  const debugMonitor = isRecord(value.debugMonitor) ? value.debugMonitor : {};
  const proximityScreenshot = isRecord(value.proximityScreenshot)
    ? value.proximityScreenshot
    : {};
  const stateChangeLogger = isRecord(value.stateChangeLogger) ? value.stateChangeLogger : {};
  return {
    screenshot: {
      filename: stringSetting(screenshot.filename, defaults.screenshot.filename),
      delaySecs: boundedNumber(screenshot.delaySecs, defaults.screenshot.delaySecs, 0.1, 30),
    },
    debugMonitor: {
      enabled: typeof debugMonitor.enabled === 'boolean'
        ? debugMonitor.enabled
        : defaults.debugMonitor.enabled,
      intervalSecs: boundedNumber(
        debugMonitor.intervalSecs,
        defaults.debugMonitor.intervalSecs,
        DEBUG_MONITOR_INTERVAL_MIN_SECS,
        DEBUG_MONITOR_INTERVAL_MAX_SECS,
      ),
      proximityThreshold: boundedNumber(
        debugMonitor.proximityThreshold,
        defaults.debugMonitor.proximityThreshold,
        0.1,
        10,
      ),
    },
    proximityScreenshot: {
      enabled: typeof proximityScreenshot.enabled === 'boolean'
        ? proximityScreenshot.enabled
        : defaults.proximityScreenshot.enabled,
      filenamePrefix: stringSetting(
        proximityScreenshot.filenamePrefix,
        defaults.proximityScreenshot.filenamePrefix,
      ),
      cooldownSecs: boundedNumber(
        proximityScreenshot.cooldownSecs,
        defaults.proximityScreenshot.cooldownSecs,
        0.1,
        10,
      ),
    },
    stateChangeLogger: {
      enabled: typeof stateChangeLogger.enabled === 'boolean'
        ? stateChangeLogger.enabled
        : defaults.stateChangeLogger.enabled,
    },
  };
}

function loadSettings(): LoadedSettings {
  const defaults = defaultSettings();
  try {
    const saved = localStorage.getItem(SETTINGS_KEY);
    return saved
      ? { settings: parseSettings(JSON.parse(saved)), error: null }
      : { settings: defaults, error: null };
  } catch (error) {
    return {
      settings: defaults,
      error: error instanceof Error ? error.message : 'Could not load saved addon settings',
    };
  }
}

function errorMessage(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

function downloadBlob(blob: Blob, filename: string): void {
  const href = URL.createObjectURL(blob);
  const anchor = document.createElement('a');
  anchor.href = href;
  anchor.download = filename;
  document.body.append(anchor);
  try {
    anchor.click();
  } finally {
    anchor.remove();
    window.setTimeout(() => URL.revokeObjectURL(href), 0);
  }
}

function pngFilename(value: string, fallback = 'gbp-viewer.png'): string {
  const safe = value.trim().replace(/[<>:"/\\|?*\u0000-\u001f]/g, '-');
  if (!safe) return fallback;
  return safe.toLowerCase().endsWith('.png') ? safe : `${safe}.png`;
}

function filePrefix(value: string, fallback: string): string {
  return pngFilename(value, fallback).replace(/\.png$/i, '');
}

function formatRobot(robot: RobotState): Record<string, unknown> {
  return {
    robot_id: robot.robot_id,
    position: robot.pos_3d,
    velocity: robot.velocity,
    factors: robot.ir_factor_count,
    min_neighbour_distance: robot.min_neighbour_dist_3d,
    edge: robot.current_edge,
  };
}

function stateLog(event: Extract<TelemetryEvent, { type: 'state' }>): {
  level: ViewerLogLevel;
  message: string;
  details: Record<string, unknown>;
} {
  const details = { robot_id: event.robotId, change: event.change };
  switch (event.change) {
    case 'connected':
      return { level: 'info', message: `robot ${event.robotId} CONNECTED`, details };
    case 'disconnected':
      return { level: 'warn', message: `robot ${event.robotId} DISCONNECTED`, details };
    case 'edge':
      return {
        level: 'info',
        message: `robot ${event.robotId} edge ${event.from} -> ${event.to}`,
        details: { ...details, from: event.from, to: event.to },
      };
    case 'factors':
      return {
        level: 'info',
        message: `robot ${event.robotId} factors ${event.from} -> ${event.to}`,
        details: { ...details, from: event.from, to: event.to },
      };
    case 'near-collision':
      return {
        level: 'warn',
        message: `robot ${event.robotId} NEAR COLLISION dist=${event.distance.toFixed(3)}m`,
        details: { ...details, distance: event.distance },
      };
  }
}

export function AddonPanel({ store, capturePng }: AddonPanelProps) {
  const [loaded] = useState(loadSettings);
  const [settings, setSettings] = useState(loaded.settings);
  const [addonError, setAddonError] = useState<string | null>(loaded.error);
  const [capturing, setCapturing] = useState(false);
  const [scheduledDelay, setScheduledDelay] = useState<number | null>(null);
  const version = useSyncExternalStore(store.subscribe, store.getVersion, store.getVersion);
  void version;
  const logs = store.snapshot().logs;
  const recentLogs = [...logs].reverse().slice(0, 8);
  const settingsRef = useRef(settings);
  const captureBusyRef = useRef(false);
  const delayedCaptureRef = useRef<number | null>(null);
  const lastProximityCaptureRef = useRef(-Infinity);
  const proximityCaptureCountRef = useRef(0);
  settingsRef.current = settings;

  const reportError = useCallback((operation: string, error: unknown): void => {
    const message = `${operation}: ${errorMessage(error)}`;
    setAddonError(message);
    store.appendLog('system', 'error', message);
    console.error(`[viewer addon] ${message}`, error);
  }, [store]);

  const runTask = useCallback((operation: string, task: () => Promise<void>): void => {
    void task().catch((error: unknown) => reportError(operation, error));
  }, [reportError]);

  const captureAndDownload = useCallback(async (
    source: 'manual' | 'delayed' | 'proximity',
    filename: string,
    details?: Record<string, unknown>,
  ): Promise<void> => {
    if (captureBusyRef.current) throw new Error('Another screenshot is still being captured');
    captureBusyRef.current = true;
    setCapturing(true);
    try {
      const blob = await capturePng();
      downloadBlob(blob, filename);
      store.appendLog(
        'screenshot',
        'info',
        `${source} WebGL screenshot downloaded as ${filename}`,
        { ...details, bytes: blob.size, filename, trigger: source },
      );
      setAddonError(null);
    } finally {
      captureBusyRef.current = false;
      setCapturing(false);
    }
  }, [capturePng, store]);

  useEffect(() => {
    if (loaded.error) reportError('Saved addon settings', loaded.error);
  }, [loaded.error, reportError]);

  useEffect(() => {
    try {
      localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings));
    } catch (error) {
      reportError('Saving addon settings', error);
    }
  }, [reportError, settings]);

  useEffect(() => {
    const config = settings.debugMonitor;
    if (!config.enabled) return;
    const intervalSecs = boundedNumber(
      config.intervalSecs,
      DEFAULT_DEBUG_MONITOR_INTERVAL_SECS,
      DEBUG_MONITOR_INTERVAL_MIN_SECS,
      DEBUG_MONITOR_INTERVAL_MAX_SECS,
    );
    const writeDebugSnapshot = (): void => {
      const robots = [...store.robots.values()].sort((left, right) => left.robot_id - right.robot_id);
      const details = robots.map(formatRobot);
      if (robots.length === 0) {
        store.appendLog('debug', 'info', 'debug monitor: no robots tracked', { robots: details });
      } else {
        const compact = robots.map((robot) => (
          `r${robot.robot_id} pos=(${robot.pos_3d.map((value) => value.toFixed(2)).join(',')}) `
          + `vel=${robot.velocity.toFixed(3)} factors=${robot.ir_factor_count}`
        )).join(' | ');
        store.appendLog(
          'debug',
          'info',
          `${robots.length} robot(s): ${compact}`,
          { robots: details },
        );
      }
      const closeRobots = robots.filter(
        (robot) => robot.min_neighbour_dist_3d <= config.proximityThreshold,
      );
      for (const robot of closeRobots) {
        store.appendLog(
          'debug',
          'warn',
          `robot ${robot.robot_id} within ${config.proximityThreshold.toFixed(2)}m threshold`,
          formatRobot(robot),
        );
      }
    };
    writeDebugSnapshot();
    const timer = window.setInterval(writeDebugSnapshot, intervalSecs * 1_000);
    return () => window.clearInterval(timer);
  }, [
    settings.debugMonitor.enabled,
    settings.debugMonitor.intervalSecs,
    settings.debugMonitor.proximityThreshold,
    store,
  ]);

  useEffect(() => store.subscribeTelemetry((event) => {
    const current = settingsRef.current;
    if (event.type === 'state' && current.stateChangeLogger.enabled) {
      const entry = stateLog(event);
      store.appendLog('state', entry.level, entry.message, entry.details);
      return;
    }
    if (event.type !== 'proximity' || !current.proximityScreenshot.enabled) return;

    const now = performance.now();
    if (now - lastProximityCaptureRef.current < current.proximityScreenshot.cooldownSecs * 1_000) {
      return;
    }
    if (captureBusyRef.current) {
      store.appendLog(
        'proximity',
        'warn',
        `proximity capture skipped: another screenshot is still rendering`,
      );
      return;
    }
    lastProximityCaptureRef.current = now;
    const count = proximityCaptureCountRef.current;
    proximityCaptureCountRef.current += 1;
    const details = {
      robot_a: event.robotA,
      robot_b: event.robotB,
      distance: event.distance,
      d_safe: event.dSafe,
      position_a: event.positionA,
      position_b: event.positionB,
    };
    store.appendLog(
      'proximity',
      'warn',
      `robots ${event.robotA} & ${event.robotB} at ${event.distance.toFixed(3)}m`
        + ` (safe ${event.dSafe.toFixed(3)}m)`,
      details,
    );
    const prefix = filePrefix(current.proximityScreenshot.filenamePrefix, 'proximity');
    runTask(
      'Proximity screenshot',
      () => captureAndDownload(
        'proximity',
        `${prefix}-${event.robotA}-${event.robotB}-${count}.png`,
        details,
      ),
    );
  }), [captureAndDownload, runTask, store]);

  useEffect(() => () => {
    if (delayedCaptureRef.current !== null) window.clearTimeout(delayedCaptureRef.current);
  }, []);

  const scheduleScreenshot = (): void => {
    if (delayedCaptureRef.current !== null) window.clearTimeout(delayedCaptureRef.current);
    const delay = settings.screenshot.delaySecs;
    const filename = pngFilename(settings.screenshot.filename);
    setScheduledDelay(delay);
    store.appendLog('screenshot', 'info', `WebGL screenshot scheduled in ${delay.toFixed(1)}s`);
    delayedCaptureRef.current = window.setTimeout(() => {
      delayedCaptureRef.current = null;
      setScheduledDelay(null);
      runTask(
        'Delayed screenshot',
        () => captureAndDownload('delayed', filename),
      );
    }, delay * 1_000);
  };

  const exportLogs = (): void => {
    runTask('Log export', async () => {
      const entries = store.snapshot().logs;
      const exportedAt = new Date().toISOString();
      downloadBlob(
        new Blob([`${JSON.stringify({ exported_at: exportedAt, entries }, null, 2)}\n`], {
          type: 'application/json',
        }),
        `gbp-viewer-events-${exportedAt.replace(/[:.]/g, '-')}.json`,
      );
      store.appendLog('system', 'info', `exported ${entries.length} log entries`);
      setAddonError(null);
    });
  };

  return (
    <aside className="viewer-panel addon-panel" data-testid="addon-panel" aria-label="Viewer add-ons">
      <div className="panel-heading">
        <div>
          <span className="eyebrow">Browser equivalents</span>
          <h2>Add-ons</h2>
        </div>
        <span className="badge" data-testid="addon-log-count">{logs.length}</span>
      </div>

      <details className="addon-controls" open>
        <summary data-testid="addon-controls-toggle">Capture and monitoring controls</summary>

        <section className="addon-section">
          <div className="addon-section-heading">
            <strong>WebGL screenshot</strong>
            {scheduledDelay !== null && (
              <span data-testid="screenshot-scheduled">
                in {scheduledDelay.toFixed(1)}s
              </span>
            )}
          </div>
          <label className="addon-field">
            <span>Download name</span>
            <input
              type="text"
              data-testid="screenshot-filename"
              value={settings.screenshot.filename}
              onChange={(event) => setSettings((current) => ({
                ...current,
                screenshot: { ...current.screenshot, filename: event.target.value },
              }))}
            />
          </label>
          <div className="addon-field-row screenshot-actions">
            <label className="addon-field compact">
              <span>Delay (s)</span>
              <input
                type="number"
                min={0.1}
                max={30}
                step={0.1}
                data-testid="screenshot-delay"
                value={settings.screenshot.delaySecs}
                onChange={(event) => {
                  const value = event.currentTarget.valueAsNumber;
                  if (!Number.isFinite(value)) return;
                  setSettings((current) => ({
                    ...current,
                    screenshot: { ...current.screenshot, delaySecs: value },
                  }));
                }}
              />
            </label>
            <button
              type="button"
              data-testid="screenshot-schedule"
              onClick={scheduleScreenshot}
            >
              Schedule
            </button>
            <button
              className="accent-button"
              type="button"
              data-testid="screenshot-capture"
              disabled={capturing}
              onClick={() => runTask(
                'Manual screenshot',
                () => captureAndDownload(
                  'manual',
                  pngFilename(settings.screenshot.filename),
                ),
              )}
            >
              {capturing ? 'Capturing…' : 'Capture now'}
            </button>
          </div>
        </section>

        <section className="addon-section">
          <label className="addon-toggle">
            <input
              type="checkbox"
              data-testid="debug-monitor-enabled"
              checked={settings.debugMonitor.enabled}
              onChange={(event) => setSettings((current) => ({
                ...current,
                debugMonitor: { ...current.debugMonitor, enabled: event.target.checked },
              }))}
            />
            <span>Debug monitor</span>
          </label>
          <div className="addon-field-row">
            <label className="addon-field">
              <span>Interval (s)</span>
              <input
                type="number"
                min={DEBUG_MONITOR_INTERVAL_MIN_SECS}
                max={DEBUG_MONITOR_INTERVAL_MAX_SECS}
                step={0.5}
                data-testid="debug-monitor-interval"
                disabled={!settings.debugMonitor.enabled}
                value={settings.debugMonitor.intervalSecs}
                onChange={(event) => {
                  const value = event.currentTarget.valueAsNumber;
                  if (!Number.isFinite(value)) return;
                  setSettings((current) => ({
                    ...current,
                    debugMonitor: {
                      ...current.debugMonitor,
                      intervalSecs: boundedNumber(
                        value,
                        current.debugMonitor.intervalSecs,
                        DEBUG_MONITOR_INTERVAL_MIN_SECS,
                        DEBUG_MONITOR_INTERVAL_MAX_SECS,
                      ),
                    },
                  }));
                }}
              />
            </label>
            <label className="addon-field">
              <span>Proximity (m)</span>
              <input
                type="number"
                min={0.1}
                max={10}
                step={0.1}
                data-testid="debug-monitor-threshold"
                disabled={!settings.debugMonitor.enabled}
                value={settings.debugMonitor.proximityThreshold}
                onChange={(event) => {
                  const value = event.currentTarget.valueAsNumber;
                  if (!Number.isFinite(value)) return;
                  setSettings((current) => ({
                    ...current,
                    debugMonitor: {
                      ...current.debugMonitor,
                      proximityThreshold: value,
                    },
                  }));
                }}
              />
            </label>
          </div>
        </section>

        <section className="addon-section">
          <label className="addon-toggle">
            <input
              type="checkbox"
              data-testid="proximity-screenshot-enabled"
              checked={settings.proximityScreenshot.enabled}
              onChange={(event) => setSettings((current) => ({
                ...current,
                proximityScreenshot: {
                  ...current.proximityScreenshot,
                  enabled: event.target.checked,
                },
              }))}
            />
            <span>Proximity screenshot</span>
          </label>
          <div className="addon-field-row">
            <label className="addon-field">
              <span>Filename prefix</span>
              <input
                type="text"
                data-testid="proximity-screenshot-prefix"
                disabled={!settings.proximityScreenshot.enabled}
                value={settings.proximityScreenshot.filenamePrefix}
                onChange={(event) => setSettings((current) => ({
                  ...current,
                  proximityScreenshot: {
                    ...current.proximityScreenshot,
                    filenamePrefix: event.target.value,
                  },
                }))}
              />
            </label>
            <label className="addon-field">
              <span>Cooldown (s)</span>
              <input
                type="number"
                min={0.1}
                max={10}
                step={0.1}
                data-testid="proximity-screenshot-cooldown"
                disabled={!settings.proximityScreenshot.enabled}
                value={settings.proximityScreenshot.cooldownSecs}
                onChange={(event) => {
                  const value = event.currentTarget.valueAsNumber;
                  if (!Number.isFinite(value)) return;
                  setSettings((current) => ({
                    ...current,
                    proximityScreenshot: {
                      ...current.proximityScreenshot,
                      cooldownSecs: value,
                    },
                  }));
                }}
              />
            </label>
          </div>
        </section>

        <section className="addon-section addon-last-section">
          <label className="addon-toggle">
            <input
              type="checkbox"
              data-testid="state-logger-enabled"
              checked={settings.stateChangeLogger.enabled}
              onChange={(event) => setSettings((current) => ({
                ...current,
                stateChangeLogger: { enabled: event.target.checked },
              }))}
            />
            <span>State-change logger</span>
          </label>
        </section>
      </details>

      <div className="addon-log">
        <div className="addon-log-heading">
          <strong>Event log</strong>
          <div>
            <button
              type="button"
              data-testid="addon-log-clear"
              disabled={logs.length === 0}
              onClick={() => store.clearLogs()}
            >
              Clear
            </button>
            <button
              type="button"
              data-testid="addon-log-export"
              disabled={logs.length === 0}
              onClick={exportLogs}
            >
              Export JSON
            </button>
          </div>
        </div>
        <div className="addon-log-list" data-testid="addon-log-list" aria-live="polite">
          {recentLogs.length === 0 && <span className="addon-log-empty">No add-on events yet</span>}
          {recentLogs.map((entry) => (
            <div
              className={`addon-log-entry ${entry.level}`}
              data-testid="addon-log-entry"
              data-source={entry.source}
              data-level={entry.level}
              key={entry.id}
            >
              <time dateTime={new Date(entry.timestamp).toISOString()}>
                {new Date(entry.timestamp).toLocaleTimeString([], {
                  hour: '2-digit',
                  minute: '2-digit',
                  second: '2-digit',
                })}
              </time>
              <span className="addon-log-source">{entry.source}</span>
              <p>{entry.message}</p>
            </div>
          ))}
        </div>
      </div>

      {addonError && (
        <div className="addon-error" data-testid="addon-error" role="alert">
          {addonError}
        </div>
      )}
    </aside>
  );
}
