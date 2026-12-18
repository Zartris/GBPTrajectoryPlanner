#!/usr/bin/env node

import { createHash } from 'node:crypto';
import { createRequire } from 'node:module';
import fs from 'node:fs/promises';
import path from 'node:path';
import process from 'node:process';

const require = createRequire(path.join(process.env.GBP_REPO_ROOT ?? process.cwd(), 'web-viewer', 'package.json'));
const { chromium } = require('@playwright/test');

function option(name, fallback = undefined) {
  const index = process.argv.indexOf(`--${name}`);
  if (index === -1) return fallback;
  return process.argv[index + 1] ?? fallback;
}

function digest(data) {
  return createHash('sha256').update(data).digest('hex');
}

function worldDistance(left, right) {
  return Math.hypot(
    left[0] - right[0],
    left[1] - right[1],
    left[2] - right[2],
  );
}

const url = option('url');
const outputPath = option('output');
if (!url || !outputPath) {
  throw new Error('--url and --output are required');
}

const output = path.resolve(outputPath);
await fs.mkdir(path.join(output, 'camera'), { recursive: true });
await fs.mkdir(path.join(output, 'layers'), { recursive: true });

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
const browserFrames = { sent: [], received: [] };
const rawFrames = [];
const observerErrors = [];
const observer = new WebSocket(new URL('/ws', url).toString().replace(/^http/, 'ws'));
const observerOpen = new Promise((resolve, reject) => {
  observer.addEventListener('open', resolve, { once: true });
  observer.addEventListener('error', () => reject(new Error('raw WebSocket observer failed')), {
    once: true,
  });
});
observer.addEventListener('error', () => observerErrors.push('raw WebSocket observer failed'));
observer.addEventListener('message', (event) => {
  let type = 'unknown';
  let robotId = null;
  try {
    const value = JSON.parse(String(event.data));
    type = typeof value.type === 'string' ? value.type : 'unknown';
    robotId = typeof value.robot_id === 'number' ? value.robot_id : null;
  } catch {
    type = 'invalid-json';
  }
  rawFrames.push({ at: Date.now(), type, robotId });
});

page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));
page.on('websocket', (socket) => {
  socket.on('framereceived', (frame) => {
    websocket.framesReceived += 1;
    browserFrames.received.push({ at: Date.now() });
  });
  socket.on('framesent', (frame) => {
    websocket.framesSent += 1;
    browserFrames.sent.push({ at: Date.now(), payload: String(frame.payload) });
  });
});

const result = {
  url,
  actions: [],
  features: {},
  websocket,
};

async function canvasPng() {
  return page.getByTestId('fleet-canvas').screenshot({ animations: 'disabled' });
}

async function saveCanvas(name, directory = '') {
  const target = path.join(output, directory, name);
  const image = await canvasPng();
  await fs.writeFile(target, image);
  return digest(image);
}

async function assertCanvasChanged(label, before, after) {
  if (before !== after) return;
  throw new Error(`${label} did not change the rendered canvas`);
}

try {
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.locator('[data-testid="viewer-root"][data-ready="true"]').waitFor({ timeout: 20_000 });
  await page.waitForFunction(() => window.__gbpViewer?.ready() === true);
  await observerOpen;
  if (observer.readyState !== WebSocket.OPEN) {
    throw new Error('Raw WebSocket observer is not open');
  }
  if (observerErrors.length > 0) throw new Error(observerErrors.join('; '));
  result.actions.push('doctor-browser-ready');

  const liveStart = await page.evaluate(() => window.__gbpViewer.snapshot());
  if (liveStart.robots.length < 2) {
    throw new Error(`Expected at least two robots, received ${liveStart.robots.length}`);
  }
  if (!liveStart.robots.every((robot) => robot.source === 'Simulated')) {
    throw new Error('Merge scenario did not report simulated robots');
  }
  await page.waitForFunction(
    (startStates) => {
      const snapshot = window.__gbpViewer.snapshot();
      return snapshot.robots.some((robot) => {
        const start = startStates.find((candidate) => candidate.robot_id === robot.robot_id);
        return start !== undefined
          && Math.hypot(
            start.pos_3d[0] - robot.pos_3d[0],
            start.pos_3d[1] - robot.pos_3d[1],
            start.pos_3d[2] - robot.pos_3d[2],
          ) > 0.01
          && robot.velocity !== start.velocity;
      });
    },
    liveStart.robots,
    { timeout: 5_000, polling: 50 },
  );
  const liveMoved = await page.evaluate(() => window.__gbpViewer.snapshot());
  const moving = liveMoved.robots.filter((robot) => {
    const original = liveStart.robots.find((candidate) => candidate.robot_id === robot.robot_id);
    return original !== undefined
      && worldDistance(original.pos_3d, robot.pos_3d) > 0.01
      && original.velocity !== robot.velocity;
  });
  if (moving.length === 0) throw new Error('No robot position and velocity changed while live');
  await page.getByTestId('robot-select-0').click();
  await page.getByTestId('robot-panel-0').waitFor();
  const liveShot = await saveCanvas('viewer-live.png');
  result.features['live-fleet-telemetry'] = {
    ids: liveMoved.robots.map((robot) => robot.robot_id).sort(),
    sources: [...new Set(liveMoved.robots.map((robot) => robot.source))],
    moving: moving.map((robot) => robot.robot_id),
    start: liveStart.robots,
    changed: liveMoved.robots,
    selectedRobot: 0,
    screenshotSha256: liveShot,
  };
  result.actions.push('live-robot-telemetry');

  await page.waitForFunction(() => {
    const snapshot = window.__gbpViewer.snapshot();
    return snapshot.robots.some(
      (robot) => robot.ir_factor_count > 0
        && robot.active_factors.length > 0
        && robot.active_ir_timesteps.length > 0
        && robot.min_neighbour_dist_3d < 100,
    );
  }, undefined, { timeout: 15_000, polling: 50 });
  const mergeState = await page.evaluate(() => {
    const snapshot = window.__gbpViewer.snapshot();
    const robot = snapshot.robots.find(
      (candidate) => candidate.ir_factor_count > 0
        && candidate.active_factors.length > 0
        && candidate.active_ir_timesteps.length > 0
        && candidate.min_neighbour_dist_3d < 100,
    );
    return robot ?? null;
  });
  if (!mergeState) throw new Error('No factor-positive merge state was observed');

  const pauseCommandIndex = browserFrames.sent.length;
  await page.getByTestId('pause-resume').click();
  await page.getByRole('button', { name: 'Resume simulation' }).waitFor();
  await page.waitForTimeout(250);
  const quietStart = Date.now();
  const pauseStart = await page.evaluate((robotId) => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
      robot: snapshot.robots.find((candidate) => candidate.robot_id === robotId) ?? null,
    };
  }, mergeState.robot_id);
  await page.waitForTimeout(700);
  const quietEnd = Date.now();
  const pauseEnd = await page.evaluate((robotId) => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
      robot: snapshot.robots.find((candidate) => candidate.robot_id === robotId) ?? null,
    };
  }, mergeState.robot_id);
  if (!pauseStart.paused || !pauseEnd.paused) throw new Error('Simulation did not remain paused');
  if (!pauseStart.robot || !pauseEnd.robot) throw new Error('Paused robot state is missing');
  if (pauseStart.lastFrameAt !== pauseEnd.lastFrameAt) {
    throw new Error('RobotStateMsg telemetry continued during the pause quiet window');
  }
  if (worldDistance(pauseStart.robot.pos_3d, pauseEnd.robot.pos_3d) !== 0) {
    throw new Error('Robot world position changed during the pause quiet window');
  }
  const pauseCommands = browserFrames.sent.slice(pauseCommandIndex);
  if (!pauseCommands.some((frame) => frame.payload.includes('"command":"pause"'))) {
    throw new Error('Browser did not send the pause command');
  }
  const rawQuietFrames = rawFrames.filter(
    (frame) => frame.at >= quietStart && frame.at <= quietEnd,
  );
  if (rawQuietFrames.some((frame) => frame.type === 'state')) {
    throw new Error('Raw WebSocket observer received RobotStateMsg during the pause quiet window');
  }
  await saveCanvas('viewer-paused.png');
  result.features['pause-resume'] = {
    robotId: mergeState.robot_id,
    pauseStart,
    pauseEnd,
    quietWindowMs: 700,
    browserCommands: pauseCommands,
    rawQuietFrames,
  };
  result.actions.push('pause-quiet-window');

  const factorControl = page.getByTestId('layer-factors');
  if (await factorControl.getAttribute('aria-pressed') !== 'true') {
    await factorControl.click();
  }
  const factorOn = await saveCanvas('factor-links-on.png');
  await factorControl.click();
  await page.waitForTimeout(120);
  const factorOff = await saveCanvas('factor-links-off.png');
  await assertCanvasChanged('Factor link layer', factorOn, factorOff);
  await factorControl.click();
  result.features['merge-collision-avoidance'] = {
    robotId: mergeState.robot_id,
    activeFactors: mergeState.active_factors,
    factorCount: mergeState.ir_factor_count,
    activeTimesteps: mergeState.active_ir_timesteps,
    neighbourDistance: mergeState.min_neighbour_dist_3d,
    renderedDelta: { on: factorOn, off: factorOff },
  };
  result.actions.push('rendered-factor-link-delta');

  const layerResults = {};
  for (const layer of ['track', 'nodes', 'robots', 'paths', 'beliefs', 'factors', 'grid']) {
    const control = page.getByTestId(`layer-${layer}`);
    if (await control.getAttribute('aria-pressed') !== 'true') {
      await control.click();
    }
    const before = await saveCanvas(`${layer}-on.png`, 'layers');
    await control.click();
    await page.waitForTimeout(120);
    const after = await saveCanvas(`${layer}-off.png`, 'layers');
    await assertCanvasChanged(`${layer} layer`, before, after);
    await control.click();
    await page.waitForTimeout(80);
    layerResults[layer] = {
      on: before,
      off: after,
      ariaRestored: await control.getAttribute('aria-pressed'),
    };
  }
  result.features['visual-layers'] = layerResults;
  result.actions.push('all-rendered-layer-deltas');

  const canvas = page.getByTestId('fleet-canvas');
  const box = await canvas.boundingBox();
  if (!box) throw new Error('Fleet canvas has no bounding box');
  const x = box.x + box.width * 0.55;
  const y = box.y + box.height * 0.52;

  const perspective = await saveCanvas('perspective.png', 'camera');
  await page.getByTestId('camera-top').click();
  await page.waitForTimeout(200);
  const top = await saveCanvas('top.png', 'camera');
  await assertCanvasChanged('Top camera preset', perspective, top);

  await page.getByTestId('camera-perspective').click();
  await page.waitForTimeout(120);
  await page.mouse.move(x, y);
  await page.mouse.down({ button: 'left' });
  await page.mouse.move(x + 90, y + 35, { steps: 8 });
  await page.mouse.up({ button: 'left' });
  await page.waitForTimeout(160);
  const orbited = await saveCanvas('orbited.png', 'camera');
  await assertCanvasChanged('Mouse orbit', perspective, orbited);

  await page.mouse.move(x, y);
  await page.mouse.down({ button: 'right' });
  await page.mouse.move(x + 75, y + 45, { steps: 8 });
  await page.mouse.up({ button: 'right' });
  await page.waitForTimeout(160);
  const panned = await saveCanvas('panned.png', 'camera');
  await assertCanvasChanged('Mouse pan', orbited, panned);

  await page.mouse.move(x, y);
  await page.mouse.wheel(0, -500);
  await page.waitForTimeout(160);
  const zoomed = await saveCanvas('zoomed.png', 'camera');
  await assertCanvasChanged('Mouse zoom', panned, zoomed);

  await page.getByTestId(`robot-select-${pauseEnd.robot.robot_id}`).click();
  await page.getByTestId(`robot-panel-${pauseEnd.robot.robot_id}`).waitFor();
  await page.getByTestId('camera-follow').click();
  if (await page.getByTestId('camera-follow').getAttribute('aria-pressed') !== 'true') {
    throw new Error('Follow mode did not activate');
  }
  await page.waitForTimeout(120);
  const followed = await saveCanvas('follow.png', 'camera');
  await page.getByTestId('camera-reset').click();
  await page.waitForTimeout(160);
  const reset = await saveCanvas('reset.png', 'camera');
  await assertCanvasChanged('Camera reset', followed, reset);
  result.features['camera-navigation'] = {
    hashes: { perspective, top, orbited, panned, zoomed, followed, reset },
    followActivated: true,
  };
  result.actions.push('camera-presets-orbit-pan-follow-reset');

  const resumeCommandIndex = browserFrames.sent.length;
  await page.getByTestId('pause-resume').click();
  await page.waitForFunction(
    ({ robotId, position }) => {
      const robot = window.__gbpViewer
        .snapshot()
        .robots
        .find((candidate) => candidate.robot_id === robotId);
      return robot !== undefined && Math.hypot(
        robot.pos_3d[0] - position[0],
        robot.pos_3d[1] - position[1],
        robot.pos_3d[2] - position[2],
      ) > 0.03;
    },
    { robotId: pauseEnd.robot.robot_id, position: pauseEnd.robot.pos_3d },
    { timeout: 8_000, polling: 50 },
  );
  const resumed = await page.evaluate(() => window.__gbpViewer.snapshot());
  const resumedRobot = resumed.robots.find((robot) => robot.robot_id === pauseEnd.robot.robot_id);
  if (!resumedRobot) throw new Error('Robot disappeared after resume');
  const resumeCommands = browserFrames.sent.slice(resumeCommandIndex);
  if (!resumeCommands.some((frame) => frame.payload.includes('"command":"resume"'))) {
    throw new Error('Browser did not send the resume command');
  }
  result.features['pause-resume'].resume = resumedRobot;
  result.features['pause-resume'].positionAdvance = worldDistance(
    pauseEnd.robot.pos_3d,
    resumedRobot.pos_3d,
  );
  result.features['pause-resume'].resumeCommands = resumeCommands;
  await saveCanvas('viewer-resumed.png');
  result.actions.push('resume-motion');

  if (consoleErrors.length > 0) throw new Error(`Browser console errors: ${consoleErrors.join('; ')}`);
  if (pageErrors.length > 0) throw new Error(`Browser page errors: ${pageErrors.join('; ')}`);
  result.websocket = websocket;
  result.websocket.browserFrames = browserFrames;
  result.websocket.rawFrames = rawFrames;
  result.ok = true;
  await fs.writeFile(path.join(output, 'all-features.json'), `${JSON.stringify(result, null, 2)}\n`);
} catch (error) {
  result.ok = false;
  result.error = error instanceof Error ? error.message : String(error);
  result.consoleErrors = consoleErrors;
  result.pageErrors = pageErrors;
  result.websocket = websocket;
  result.websocket.browserFrames = browserFrames;
  result.websocket.rawFrames = rawFrames;
  result.websocket.observerErrors = observerErrors;
  await fs.writeFile(path.join(output, 'all-features.json'), `${JSON.stringify(result, null, 2)}\n`);
  await page.screenshot({ path: path.join(output, 'viewer-failure.png'), fullPage: true }).catch(() => {});
  throw error;
} finally {
  observer.close();
  await browser.close();
}
