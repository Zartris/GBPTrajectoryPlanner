#!/usr/bin/env node

import fs from 'node:fs/promises';
import path from 'node:path';
import process from 'node:process';
import { chromium } from '@playwright/test';

function option(name, fallback = undefined) {
  const index = process.argv.indexOf(`--${name}`);
  if (index === -1) return fallback;
  return process.argv[index + 1] ?? fallback;
}

const url = option('url', process.env.VIEWER_URL ?? 'http://127.0.0.1:5173');
const outputPath = option('output');
if (!outputPath) throw new Error('--output is required');
const output = path.resolve(outputPath);
await fs.mkdir(output, { recursive: true });

const browserOptions = {
  headless: true,
  args: ['--disable-dev-shm-usage', '--enable-unsafe-swiftshader'],
};
if (process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE) {
  browserOptions.executablePath = process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE;
}

const browser = await chromium.launch(browserOptions);
const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, deviceScaleFactor: 1 });
const consoleErrors = [];
const pageErrors = [];
const websocket = { framesReceived: 0, framesSent: 0 };

page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));
page.on('websocket', (socket) => {
  socket.on('framereceived', () => { websocket.framesReceived += 1; });
  socket.on('framesent', () => { websocket.framesSent += 1; });
});

const result = {
  url,
  actions: [],
};

try {
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.locator('[data-testid="viewer-root"][data-ready="true"]').waitFor({ timeout: 20_000 });
  await page.waitForFunction(() => window.__gbpViewer?.ready() === true);
  result.actions.push('wait-for-production-telemetry');

  await page.getByTestId('state-logger-enabled').check();
  await page.waitForFunction(() => {
    const saved = localStorage.getItem('gbp-viewer-addons-v1');
    if (!saved) return false;
    const parsed = JSON.parse(saved);
    return parsed.stateChangeLogger?.enabled === true;
  });
  await page.reload({ waitUntil: 'domcontentloaded' });
  await page.locator('[data-testid="viewer-root"][data-ready="true"]').waitFor({ timeout: 20_000 });
  await page.waitForFunction(
    () => window.__gbpViewer
      .snapshot()
      .logs
      .some((entry) => (
        entry.source === 'state'
        && entry.details?.change === 'connected'
      )),
    undefined,
    { timeout: 12_000 },
  );
  const stateLog = await page.evaluate(() => window.__gbpViewer
    .snapshot()
    .logs
    .find((entry) => entry.source === 'state' && entry.details?.change === 'connected')
    ?? null);
  if (!stateLog) throw new Error('State-change logger did not record production robot connection');
  result.stateLog = stateLog;
  result.actions.push('state-change-connected-log');

  const before = await page.evaluate(() => window.__gbpViewer.snapshot());
  if (!Array.isArray(before.robots) || before.robots.length < 2) {
    throw new Error(`Expected at least two robots, received ${before.robots?.length ?? 0}`);
  }
  result.before = before;
  await page.screenshot({ path: path.join(output, 'viewer.png'), fullPage: true });

  await page.getByTestId('robot-select-0').click();
  await page.getByTestId('robot-panel-0').waitFor();
  result.actions.push('select-robot-0');

  await page.getByTestId('simulation-pace').selectOption('4');
  await page.waitForFunction(
    () => [0, 1].some((robotId) => {
      const orientation = window.__gbpViewer.orientation(robotId);
      return orientation !== null && Math.abs(orientation.pitch) > 1;
    }),
    undefined,
    { timeout: 12_000, polling: 50 },
  );
  const orientationProof = await page.evaluate(() => {
    for (const robotId of [0, 1]) {
      const robot = window.__gbpViewer.snapshot().robots.find((candidate) => candidate.robot_id === robotId);
      const orientation = window.__gbpViewer.orientation(robotId);
      if (
        robot
        && orientation
        && Math.abs(orientation.pitch) > 1
        && orientation.roll === 0
      ) {
        return { robotId, edge: robot.current_edge, position: robot.pos_3d, ...orientation };
      }
    }
    return null;
  });
  await page.getByTestId('simulation-pace').selectOption('1');
  if (!orientationProof) throw new Error('No uphill robot orientation was observed');
  result.orientation = orientationProof;
  result.actions.push('uphill-pitch');

  const screenshotDownloadPromise = page.waitForEvent('download');
  await page.getByTestId('screenshot-capture').click();
  const screenshotDownload = await screenshotDownloadPromise;
  const screenshotPath = path.join(output, 'manual-webgl-viewer.png');
  await screenshotDownload.saveAs(screenshotPath);
  const screenshot = await fs.readFile(screenshotPath);
  const pngSignature = Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
  if (screenshot.length < 1_000 || !screenshot.subarray(0, 8).equals(pngSignature)) {
    throw new Error(`Manual WebGL download is not a non-empty PNG (${screenshot.length} bytes)`);
  }
  result.manualScreenshot = {
    suggestedFilename: screenshotDownload.suggestedFilename(),
    path: screenshotPath,
    bytes: screenshot.length,
  };
  result.actions.push('manual-webgl-screenshot-download');

  await page.getByTestId('screenshot-delay').fill('0.2');
  await page.getByTestId('screenshot-filename').fill('gbp-delayed.png');
  const delayedDownloadPromise = page.waitForEvent('download', { timeout: 5_000 });
  await page.getByTestId('screenshot-schedule').click();
  const delayedDownload = await delayedDownloadPromise;
  const delayedScreenshotPath = path.join(output, 'delayed-webgl-viewer.png');
  await delayedDownload.saveAs(delayedScreenshotPath);
  const delayedScreenshot = await fs.readFile(delayedScreenshotPath);
  if (
    delayedScreenshot.length < 1_000
    || !delayedScreenshot.subarray(0, 8).equals(pngSignature)
  ) {
    throw new Error(
      `Delayed WebGL download is not a non-empty PNG (${delayedScreenshot.length} bytes)`,
    );
  }
  result.delayedScreenshot = {
    suggestedFilename: delayedDownload.suggestedFilename(),
    path: delayedScreenshotPath,
    bytes: delayedScreenshot.length,
  };
  result.actions.push('delayed-webgl-screenshot-download');

  await page.getByTestId('debug-monitor-enabled').check();
  await page.getByTestId('debug-monitor-interval').fill('0.5');
  await page.getByTestId('debug-monitor-threshold').fill('2');
  await page.waitForFunction(
    () => window.__gbpViewer
      .snapshot()
      .logs
      .some((entry) => (
        entry.source === 'debug'
        && Array.isArray(entry.details?.robots)
        && entry.details.robots.length >= 2
      )),
    undefined,
    { timeout: 3_000 },
  );
  const debugLog = await page.evaluate(() => window.__gbpViewer
    .snapshot()
    .logs
    .find((entry) => entry.source === 'debug' && Array.isArray(entry.details?.robots))
    ?? null);
  if (!debugLog) throw new Error('Debug monitor did not record production robot telemetry');
  result.debugLog = debugLog;
  result.actions.push('debug-monitor-production-log');

  const proximityDownloadPromise = page.waitForEvent('download', { timeout: 12_000 });
  await page.getByTestId('proximity-screenshot-enabled').check();
  const proximityDownload = await proximityDownloadPromise;
  await page.getByTestId('proximity-screenshot-enabled').uncheck();
  const proximityScreenshotPath = path.join(output, 'proximity-webgl-viewer.png');
  await proximityDownload.saveAs(proximityScreenshotPath);
  const proximityScreenshot = await fs.readFile(proximityScreenshotPath);
  if (
    proximityScreenshot.length < 1_000
    || !proximityScreenshot.subarray(0, 8).equals(pngSignature)
  ) {
    throw new Error(
      `Proximity WebGL download is not a non-empty PNG (${proximityScreenshot.length} bytes)`,
    );
  }
  result.proximityScreenshot = {
    suggestedFilename: proximityDownload.suggestedFilename(),
    path: proximityScreenshotPath,
    bytes: proximityScreenshot.length,
  };
  result.actions.push('proximity-webgl-screenshot-download');

  const logDownloadPromise = page.waitForEvent('download', {
    predicate: (download) => download.suggestedFilename().endsWith('.json'),
  });
  await page.getByTestId('addon-log-export').click();
  const logDownload = await logDownloadPromise;
  const logExportPath = path.join(output, 'addon-events.json');
  await logDownload.saveAs(logExportPath);
  const logExport = JSON.parse(await fs.readFile(logExportPath, 'utf8'));
  if (
    !Array.isArray(logExport.entries)
    || !logExport.entries.some((entry) => entry.source === 'state')
    || !logExport.entries.some((entry) => entry.source === 'debug')
  ) {
    throw new Error('Exported event log is missing state/debug entries');
  }
  result.logExport = {
    suggestedFilename: logDownload.suggestedFilename(),
    path: logExportPath,
    entries: logExport.entries.length,
  };
  result.actions.push('export-event-log');

  const selectedBeforePause = await page.evaluate(() => {
    const snapshot = window.__gbpViewer.snapshot();
    return snapshot.robots.find((robot) => robot.robot_id === 0) ?? null;
  });
  if (!selectedBeforePause) throw new Error('Robot 0 disappeared before pause');
  await page.getByTestId('pause-resume').click();
  await page.getByRole('button', { name: 'Resume simulation' }).waitFor();
  await page.waitForTimeout(250);
  const pauseStart = await page.evaluate(() => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      robot: snapshot.robots.find((robot) => robot.robot_id === 0) ?? null,
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
    };
  });
  await page.waitForTimeout(700);
  const pauseEnd = await page.evaluate(() => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      robot: snapshot.robots.find((robot) => robot.robot_id === 0) ?? null,
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
    };
  });
  if (!pauseStart.robot || !pauseEnd.robot) throw new Error('Robot state missing while paused');
  if (!pauseStart.paused || !pauseEnd.paused) throw new Error('Viewer did not enter paused state');
  if (pauseStart.lastFrameAt !== pauseEnd.lastFrameAt) {
    throw new Error('Robot telemetry continued during the pause quiet window');
  }
  if (pauseStart.robot.position_s !== pauseEnd.robot.position_s) {
    throw new Error('Robot position changed during the pause quiet window');
  }
  result.pause = { start: pauseStart, end: pauseEnd, quietWindowMs: 700 };
  result.actions.push('pause-quiet-window');

  await page.getByTestId('pause-resume').click();
  await page.waitForFunction(
    (start) => {
      const robot = window.__gbpViewer
        .snapshot()
        .robots
        .find((candidate) => candidate.robot_id === 0);
      if (!robot) return false;
      const [x, y, z] = robot.pos_3d;
      const [startX, startY, startZ] = start.pos;
      return Math.hypot(x - startX, y - startY, z - startZ) > 0.03;
    },
    { pos: pauseEnd.robot.pos_3d },
    { timeout: 8_000 },
  );
  const resumed = await page.evaluate(() => window.__gbpViewer.snapshot());
  result.resumed = resumed;
  result.actions.push('resume-motion');
  await page.screenshot({ path: path.join(output, 'viewer-resumed.png'), fullPage: true });

  const factorsBefore = await page.getByTestId('layer-factors').getAttribute('aria-pressed');
  await page.getByTestId('layer-factors').click();
  const factorsAfter = await page.getByTestId('layer-factors').getAttribute('aria-pressed');
  if (factorsBefore === factorsAfter) throw new Error('Factor layer did not toggle');
  await page.getByTestId('layer-factors').click();
  result.layers = { factorsBefore, factorsAfter };
  result.actions.push('toggle-factor-layer');

  await page.getByTestId('camera-top').click();
  result.actions.push('camera-top');
  await page.getByTestId('camera-perspective').click();
  await page.getByTestId('camera-follow').click();
  await page.getByTestId('camera-reset').click();
  result.actions.push('camera-perspective-follow-reset');

  if (consoleErrors.length > 0) throw new Error(`Browser console errors: ${consoleErrors.join('; ')}`);
  if (pageErrors.length > 0) throw new Error(`Browser page errors: ${pageErrors.join('; ')}`);
  result.websocket = websocket;
  result.ok = true;
  await fs.writeFile(path.join(output, 'browser-journey.json'), `${JSON.stringify(result, null, 2)}\n`);
} catch (error) {
  result.ok = false;
  result.error = error instanceof Error ? error.message : String(error);
  result.consoleErrors = consoleErrors;
  result.pageErrors = pageErrors;
  result.websocket = websocket;
  await fs.writeFile(path.join(output, 'browser-journey.json'), `${JSON.stringify(result, null, 2)}\n`);
  await page.screenshot({ path: path.join(output, 'viewer-failure.png'), fullPage: true }).catch(() => {});
  throw error;
} finally {
  await browser.close();
}
