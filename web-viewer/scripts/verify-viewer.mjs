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
const cameraOnly = option('camera-only') === 'true';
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

  const before = await page.evaluate(() => window.__gbpViewer.snapshot());
  if (!Array.isArray(before.robots) || before.robots.length < 2) {
    throw new Error(`Expected at least two robots, received ${before.robots?.length ?? 0}`);
  }
  result.before = before;
  await page.screenshot({ path: path.join(output, 'viewer.png'), fullPage: true });

  await page.getByTestId('robot-select-0').click();
  await page.getByTestId('robot-panel-0').waitFor();
  result.actions.push('select-robot-0');

  if (!cameraOnly) {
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
  }

  await page.getByTestId('camera-top').click();
  result.actions.push('camera-top');
  await page.getByTestId('camera-perspective').click();
  await page.getByTestId('camera-follow').click();
  await page.getByTestId('camera-reset').click();
  result.actions.push('camera-perspective-follow-reset');

  const resetBaseline = await page.evaluate(() => window.__gbpViewer.camera());
  const canvas = page.getByTestId('fleet-canvas');
  const canvasBox = await canvas.boundingBox();
  if (!canvasBox) throw new Error('Fleet canvas has no bounding box');
  const dragX = canvasBox.x + canvasBox.width * 0.55;
  const dragY = canvasBox.y + canvasBox.height * 0.52;

  await page.getByTestId('camera-follow').click();
  await page.waitForFunction(() => window.__gbpViewer.camera().following);
  await page.getByTestId('camera-mode').click();
  await page.waitForFunction(
    () => window.__gbpViewer.camera().mode === 'pan'
      && !window.__gbpViewer.camera().following,
  );
  if (await page.getByTestId('camera-follow').getAttribute('aria-pressed') !== 'false') {
    throw new Error('Switching to Pan did not exit follow mode');
  }
  if (await page.getByTestId('camera-mouse-primary').textContent() !== 'Drag to pan') {
    throw new Error('Pan mode did not update the primary mouse caption');
  }
  if (await page.getByTestId('camera-mouse-secondary').textContent() !== 'Right drag to orbit') {
    throw new Error('Pan mode did not update the secondary mouse caption');
  }

  const beforeMousePan = await page.evaluate(() => window.__gbpViewer.camera());
  await page.mouse.move(dragX, dragY);
  await page.mouse.down({ button: 'left' });
  await page.mouse.move(dragX + 70, dragY + 35, { steps: 8 });
  await page.mouse.up({ button: 'left' });
  await page.waitForFunction(
    (target) => {
      const next = window.__gbpViewer.camera().target;
      return Math.hypot(next[0] - target[0], next[1] - target[1], next[2] - target[2]) > 0.001;
    },
    beforeMousePan.target,
  );

  const beforePanKey = await page.evaluate(() => window.__gbpViewer.camera());
  await canvas.focus();
  await page.keyboard.press('d');
  await page.waitForFunction(
    (target) => {
      const next = window.__gbpViewer.camera().target;
      return Math.hypot(next[0] - target[0], next[1] - target[1], next[2] - target[2]) > 0.001;
    },
    beforePanKey.target,
  );
  result.actions.push('pan-mode-exits-follow-and-pans');

  await page.getByTestId('camera-mode').click();
  await page.waitForFunction(() => window.__gbpViewer.camera().mode === 'orbit');
  if (await page.getByTestId('camera-mouse-primary').textContent() !== 'Drag to orbit') {
    throw new Error('Orbit mode did not restore the primary mouse caption');
  }
  if (await page.getByTestId('camera-mouse-secondary').textContent() !== 'Right drag to pan') {
    throw new Error('Orbit mode did not restore the secondary mouse caption');
  }
  await page.getByTestId('camera-reset').click();
  await page.waitForTimeout(100);
  result.actions.push('camera-caption-follows-mode');

  await canvas.focus();
  await page.keyboard.press('c');
  await page.waitForFunction(
    () => window.__gbpViewer.camera().mode === 'pan'
      && document.querySelector('[data-testid="fleet-canvas"]')?.getAttribute('data-camera-mode') === 'pan',
  );
  await page.keyboard.press('c');
  await page.waitForFunction(() => window.__gbpViewer.camera().mode === 'orbit');
  const orbitBeforePanKey = await page.evaluate(() => window.__gbpViewer.camera());
  await page.keyboard.press('d');
  await page.waitForTimeout(100);
  const orbitAfterPanKey = await page.evaluate(() => window.__gbpViewer.camera());
  if (
    Math.hypot(
      orbitAfterPanKey.target[0] - orbitBeforePanKey.target[0],
      orbitAfterPanKey.target[1] - orbitBeforePanKey.target[1],
      orbitAfterPanKey.target[2] - orbitBeforePanKey.target[2],
    ) > 0.0001
  ) {
    throw new Error('WASD panned the camera while in orbit mode');
  }
  await page.keyboard.press('c');
  await page.waitForFunction(() => window.__gbpViewer.camera().mode === 'pan');
  result.actions.push('keypress-camera-mode-toggle');

  await page.getByTestId('simulation-pace').focus();
  await page.keyboard.press('c');
  const modeAfterFormFocus = await page.evaluate(() => window.__gbpViewer.camera().mode);
  if (modeAfterFormFocus !== 'pan') {
    throw new Error('Camera keyboard input was not ignored for a form control');
  }
  result.actions.push('ignore-camera-keypress-in-form-control');

  await page.getByTestId('robot-select-0').click();
  await page.getByTestId('robot-panel-0').waitFor();
  await canvas.focus();
  await page.keyboard.press('Tab');
  await page.waitForFunction(
    () => window.__gbpViewer.camera().following
      && window.__gbpViewer.snapshot().selectedRobot === 1,
  );
  await page.keyboard.press('Tab');
  await page.waitForFunction(
    () => window.__gbpViewer.camera().following
      && window.__gbpViewer.snapshot().selectedRobot === 0,
  );
  result.actions.push('keypress-follow-cycle');

  await page.keyboard.press('Escape');
  await page.waitForFunction(() => !window.__gbpViewer.camera().following);
  if (await page.getByTestId('camera-follow').getAttribute('aria-pressed') !== 'false') {
    throw new Error('Escape did not exit follow mode');
  }
  result.actions.push('keypress-exit-follow');

  const beforePan = await page.evaluate(() => window.__gbpViewer.camera());
  await page.keyboard.press('d');
  await page.waitForFunction(
    (target) => {
      const next = window.__gbpViewer.camera().target;
      return Math.hypot(next[0] - target[0], next[1] - target[1], next[2] - target[2]) > 0.001;
    },
    beforePan.target,
  );
  const afterD = await page.evaluate(() => window.__gbpViewer.camera());
  await page.keyboard.press('ArrowUp');
  await page.waitForFunction(
    (target) => {
      const next = window.__gbpViewer.camera().target;
      return Math.hypot(next[0] - target[0], next[1] - target[1], next[2] - target[2]) > 0.001;
    },
    afterD.target,
  );
  result.actions.push('keypress-pan-wasd-arrow');

  await page.keyboard.press('c');
  await page.waitForFunction(() => window.__gbpViewer.camera().mode === 'orbit');
  await page.mouse.move(dragX, dragY);
  await page.mouse.down({ button: 'left' });
  await page.mouse.move(dragX + 85, dragY + 30, { steps: 3 });
  await page.mouse.up({ button: 'left' });
  await page.keyboard.press('r');
  await page.waitForFunction(
    (baseline) => {
      const camera = window.__gbpViewer.camera();
      return camera.mode === 'orbit'
        && !camera.following
        && camera.position.every((value, index) => Math.abs(value - baseline.position[index]) < 0.001)
        && camera.target.every((value, index) => Math.abs(value - baseline.target[index]) < 0.001)
        && camera.up.every((value, index) => Math.abs(value - baseline.up[index]) < 0.001);
    },
    resetBaseline,
  );
  const resetImmediately = await page.evaluate(() => window.__gbpViewer.camera());
  await page.waitForTimeout(500);
  const resetAfterDamping = await page.evaluate(() => window.__gbpViewer.camera());
  if (
    resetAfterDamping.position.some(
      (value, index) => Math.abs(value - resetBaseline.position[index]) >= 0.001,
    )
    || resetAfterDamping.target.some(
      (value, index) => Math.abs(value - resetBaseline.target[index]) >= 0.001,
    )
    || resetAfterDamping.up.some(
      (value, index) => Math.abs(value - resetBaseline.up[index]) >= 0.001,
    )
  ) {
    throw new Error('Camera reset drifted after OrbitControls damping settled');
  }
  result.keyboard = {
    resetBaseline,
    modeAfterFormFocus,
    resetImmediately,
    resetAfterDamping,
  };
  result.actions.push('keypress-reset-immediately-after-drag');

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
