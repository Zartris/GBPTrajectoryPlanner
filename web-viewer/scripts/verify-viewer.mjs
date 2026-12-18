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

async function expectText(testId, expected) {
  const locator = page.getByTestId(testId);
  await locator.waitFor();
  const actual = (await locator.textContent())?.trim() ?? '';
  if (actual !== expected) {
    throw new Error(`${testId}: expected "${expected}", received "${actual}"`);
  }
}

async function verifyInspectorViewport(name, viewport, expectedWidth) {
  await page.setViewportSize(viewport);
  const geometry = await page.getByTestId('robot-panel-0').evaluate((panel) => {
    const stage = panel.closest('.stage');
    const topbar = document.querySelector('.topbar');
    const factorWrap = panel.querySelector('[data-testid="inspect-factors"]');
    if (!stage || !topbar || !factorWrap) {
      throw new Error('Inspector responsive check is missing a required element');
    }

    panel.scrollTop = 0;
    const panelRect = panel.getBoundingClientRect();
    const stageRect = stage.getBoundingClientRect();
    const topbarRect = topbar.getBoundingClientRect();
    const closeRect = panel.querySelector('.icon-button')?.getBoundingClientRect();
    if (!closeRect) throw new Error('Inspector close button is missing');

    panel.scrollTop = panel.scrollHeight;
    factorWrap.scrollTop = factorWrap.scrollHeight;
    const lastFactorRect = factorWrap.querySelector('tbody tr:last-child')?.getBoundingClientRect();
    const factorWrapRect = factorWrap.getBoundingClientRect();
    if (!lastFactorRect) throw new Error('Inspector factor rows are missing');

    return {
      panel: {
        top: panelRect.top,
        right: panelRect.right,
        bottom: panelRect.bottom,
        left: panelRect.left,
        width: panelRect.width,
      },
      stage: {
        top: stageRect.top,
        right: stageRect.right,
        bottom: stageRect.bottom,
        width: stageRect.width,
      },
      topbarBottom: topbarRect.bottom,
      closeButtonVisible: closeRect.top >= panelRect.top && closeRect.bottom <= panelRect.bottom,
      clientHeight: panel.clientHeight,
      scrollHeight: panel.scrollHeight,
      lastFactorVisible:
        factorWrapRect.top >= panelRect.top
        && factorWrapRect.bottom <= panelRect.bottom
        && lastFactorRect.top >= factorWrapRect.top
        && lastFactorRect.bottom <= factorWrapRect.bottom,
    };
  });

  if (geometry.panel.top < geometry.topbarBottom - 0.5) {
    throw new Error(`${name}: inspector is clipped beneath the topbar`);
  }
  if (
    geometry.panel.bottom > geometry.stage.bottom + 0.5
    || geometry.panel.top < geometry.stage.top - 0.5
  ) {
    throw new Error(`${name}: inspector extends outside the stage`);
  }
  if (Math.abs(geometry.panel.width - expectedWidth) > 0.5) {
    throw new Error(
      `${name}: inspector width expected ${expectedWidth}, received ${geometry.panel.width}`,
    );
  }
  if (!geometry.closeButtonVisible) {
    throw new Error(`${name}: inspector close button is not visible`);
  }
  if (!geometry.lastFactorVisible) {
    throw new Error(`${name}: inspector bottom content cannot be reached`);
  }

  await page.screenshot({
    path: path.join(output, `inspector-${name}.png`),
    fullPage: true,
  });
  return geometry;
}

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

  const orientationProof = await page.evaluate(() => {
    for (const robotId of [0, 1]) {
      const robot = window.__gbpViewer.snapshot().robots.find((candidate) => candidate.robot_id === robotId);
      const orientation = window.__gbpViewer.orientation(robotId);
      if (robot && orientation) {
        return { robotId, edge: robot.current_edge, position: robot.pos_3d, ...orientation };
      }
    }
    return null;
  });
  if (!orientationProof) throw new Error('No robot orientation was available');
  result.orientation = orientationProof;
  result.actions.push('orientation-visible');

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

  const inspectedRobot = pauseEnd.robot;
  const inspectedOrientation = await page.evaluate(() => window.__gbpViewer.orientation(0));
  if (!inspectedOrientation) throw new Error('Robot 0 orientation is unavailable');
  const formatIds = (values) => values.length > 0 ? values.join(', ') : 'none';
  const formatDistance = (value) => value > 90 ? '—' : `${value.toFixed(2)} m`;
  await expectText('robot-source', inspectedRobot.source);
  await expectText('robot-commanded-velocity', `${inspectedRobot.velocity.toFixed(3)} m/s`);
  await expectText('robot-raw-velocity', `${inspectedRobot.raw_gbp_velocity.toFixed(3)} m/s`);
  await expectText('robot-route-position', `${inspectedRobot.position_s.toFixed(3)} m`);
  await expectText('robot-current-edge', String(inspectedRobot.current_edge));
  await expectText('robot-neighbour-distance', formatDistance(inspectedRobot.min_neighbour_dist_3d));
  await expectText('robot-active-neighbours', formatIds(inspectedRobot.active_factors));
  await expectText('robot-ir-count', String(inspectedRobot.ir_factor_count));
  await expectText('robot-ir-timesteps', formatIds(inspectedRobot.active_ir_timesteps));
  await expectText('robot-planned-edges', formatIds(inspectedRobot.planned_edges));
  await expectText('robot-pitch', `${inspectedOrientation.pitch.toFixed(1)}°`);
  await expectText('robot-yaw', `${inspectedOrientation.yaw.toFixed(1)}°`);
  await expectText('robot-roll', `${inspectedOrientation.roll.toFixed(1)}°`);

  await page.getByTestId('robot-beliefs').waitFor();
  if (await page.locator('[data-testid^="robot-belief-"]').count() !== inspectedRobot.belief_means.length * 3) {
    throw new Error('Belief inspector did not expose every mean and variance row');
  }
  for (const [index, mean] of inspectedRobot.belief_means.entries()) {
    await expectText(`robot-belief-mean-${index}`, mean.toFixed(3));
    await expectText(
      `robot-belief-variance-${index}`,
      inspectedRobot.belief_vars[index].toFixed(6),
    );
  }
  result.inspectionParity = {
    robot: inspectedRobot,
    orientation: inspectedOrientation,
    beliefVariables: inspectedRobot.belief_means.length,
  };
  result.actions.push('inspect-live-state-parity');

  await page.getByTestId('inspect-robot-0').click();
  await page.getByTestId('inspect-result').waitFor({ timeout: 8_000 });
  const inspect = await page.evaluate(() => window.__gbpViewer.snapshot().inspect);
  if (!inspect || inspect.robot_id !== 0 || inspect.variable_k !== 0) {
    throw new Error('Inspection response did not match robot 0 variable k=0');
  }
  await expectText('inspect-robot-id', String(inspect.robot_id));
  await expectText('inspect-variable-k', String(inspect.variable_k));
  await expectText('inspect-mean', inspect.mean.toFixed(3));
  await expectText('inspect-variance', inspect.variance.toFixed(6));
  await expectText('inspect-eta', inspect.eta.toFixed(6));
  await expectText('inspect-lambda', inspect.lambda.toFixed(6));
  await expectText('inspect-connected-count', String(inspect.num_connected_factors));
  await page.getByTestId('inspect-factors').waitFor();
  for (const [index, factor] of inspect.factors.entries()) {
    await expectText(`inspect-factor-kind-${index}`, factor.kind);
    await expectText(`inspect-factor-eta-${index}`, factor.msg_eta.toFixed(6));
    await expectText(`inspect-factor-lambda-${index}`, factor.msg_lambda.toFixed(6));
  }
  if (inspect.num_connected_factors !== inspect.factors.length) {
    throw new Error('Inspection factor count did not match the rendered factor summaries');
  }
  result.inspect = inspect;
  result.actions.push('inspect-factor-parity');

  result.responsive = {
    laptop: await verifyInspectorViewport(
      'laptop',
      { width: 1280, height: 720 },
      370,
    ),
    mobile: await verifyInspectorViewport(
      'mobile',
      { width: 375, height: 667 },
      347,
    ),
  };
  result.actions.push('inspect-responsive-viewports');
  await page.setViewportSize({ width: 1440, height: 900 });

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
