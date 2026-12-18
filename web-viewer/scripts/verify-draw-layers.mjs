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

function renderTotal(geometry) {
  const render = geometry.render;
  return render.calls + render.triangles + render.lines + render.points;
}

const url = option('url', process.env.VIEWER_URL ?? 'http://127.0.0.1:5173');
const outputPath = option('output');
if (!outputPath) throw new Error('--output is required');
const requireIr = option('require-ir', 'true') === 'true';
const requireCollision = option('require-collision', 'false') === 'true';
const output = path.resolve(outputPath);
await fs.mkdir(output, { recursive: true });

const browser = await chromium.launch({
  headless: true,
  args: ['--disable-dev-shm-usage', '--enable-unsafe-swiftshader'],
  ...(process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE
    ? { executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE }
    : {}),
});
const page = await browser.newPage({
  viewport: { width: 1440, height: 900 },
  deviceScaleFactor: 1,
});
const consoleErrors = [];
const pageErrors = [];
page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));

const layerKeys = [
  'collisions',
  'track',
  'mainlines',
  'markers',
  'nodes',
  'edges',
  'robots',
  'paths',
  'beliefs',
  'factors',
  'uncertainty',
  'traces',
  'communication',
  'safetyDistance',
  'colliders',
  'grid',
];
const result = {
  url,
  actions: [],
  assertions: [],
};

try {
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.locator('[data-testid="viewer-root"]').waitFor();
  await page.waitForFunction(() => window.__gbpViewer?.ready() === true, undefined, {
    timeout: 20_000,
    polling: 50,
  });
  const status = await page.evaluate(() => window.__gbpViewer.status());
  if (!status || status.d_safe <= 0 || status.activation_range <= 0) {
    throw new Error(`Invalid draw ranges in viewer status: ${JSON.stringify(status)}`);
  }
  result.status = status;
  result.assertions.push('status-exposes-d-safe-and-activation-range');

  const defaultPressed = Object.fromEntries(await Promise.all(layerKeys.map(async (key) => [
    key,
    await page.getByTestId(`layer-${key}`).getAttribute('aria-pressed') === 'true',
  ])));
  await page.getByTestId('simulation-pace').selectOption('4');
  await page.getByTestId('layers-all').click();
  await page.waitForFunction(
    ({ collision, ir }) => {
      const snapshot = window.__gbpViewer.snapshot();
      const geometry = window.__gbpViewer.geometry();
      const traceReady = Object.values(geometry.traceSamples).some((samples) => samples >= 2);
      const irReady = !ir
        || (
          geometry.layers.factors.renderedObjectCount > 0
          && geometry.layers.safetyDistance.renderedObjectCount > 0
        );
      const collisionReady = !collision
        || (
          snapshot.collisions.length > 0
          && geometry.layers.collisions.renderedObjectCount > 0
        );
      const ready = snapshot.robots.length >= 2 && traceReady && irReady && collisionReady;
      if (ready && !snapshot.paused) {
        document.querySelector('[data-testid="pause-resume"]').click();
      }
      return ready;
    },
    { collision: requireCollision, ir: requireIr },
    { timeout: 30_000, polling: 50 },
  );
  const geometryChanges = {};
  const verifyLayer = async (key, required) => {
    const button = page.getByTestId(`layer-${key}`);
    const baseline = await page.evaluate(() => window.__gbpViewer.geometry());
    if (baseline.layers[key].renderedObjectCount === 0) {
      if (required) throw new Error(`${key} layer has no rendered geometry`);
      geometryChanges[key] = { skipped: 'no active geometry' };
      return;
    }

    const baselineTotal = renderTotal(baseline);
    await button.click();
    await page.waitForTimeout(50);
    const hidden = await page.evaluate(() => window.__gbpViewer.geometry());
    if (hidden.layers[key].renderedObjectCount !== 0) {
      throw new Error(`${key} still contributes rendered objects after hiding`);
    }
    if (renderTotal(hidden) >= baselineTotal) {
      throw new Error(`${key} did not reduce the WebGL render total`);
    }

    await button.click();
    await page.waitForTimeout(50);
    const restored = await page.evaluate(() => window.__gbpViewer.geometry());
    if (restored.layers[key].renderedObjectCount === 0) {
      throw new Error(`${key} did not restore rendered geometry`);
    }
    geometryChanges[key] = {
      objectCount: restored.layers[key].objectCount,
      visibleRenderTotal: renderTotal(restored),
      hiddenRenderTotal: renderTotal(hidden),
    };
  };

  const dynamicChecks = [];
  if (requireIr) dynamicChecks.push('factors', 'safetyDistance');
  if (requireCollision) dynamicChecks.push('collisions');
  for (const key of dynamicChecks) {
    await verifyLayer(key, true);
  }
  for (const key of ['factors', 'safetyDistance', 'collisions']) {
    if (!dynamicChecks.includes(key)) geometryChanges[key] = { skipped: 'not required' };
  }

  await page.getByTestId('simulation-pace').selectOption('1');
  await page.getByRole('button', { name: 'Resume simulation' }).waitFor();
  await page.waitForTimeout(120);
  result.actions.push('show-all-and-pause-production-telemetry');

  for (const key of layerKeys.filter(
    (candidate) => !['collisions', 'factors', 'safetyDistance'].includes(candidate),
  )) {
    await verifyLayer(key, false);
  }
  result.geometryChanges = geometryChanges;
  result.assertions.push('each-layer-toggle-changes-rendered-geometry');
  await page.screenshot({
    path: path.join(output, 'viewer-draw-layers.png'),
    fullPage: true,
  });

  await page.getByTestId('layers-none').click();
  await page.waitForTimeout(50);
  const none = await page.evaluate(() => ({
    geometry: window.__gbpViewer.geometry(),
    pressed: [...document.querySelectorAll('[data-testid^="layer-"]')]
      .map((element) => element.getAttribute('aria-pressed')),
  }));
  if (none.pressed.some((value) => value !== 'false') || renderTotal(none.geometry) !== 0) {
    throw new Error('None did not hide every draw layer');
  }
  result.actions.push('layers-none');

  await page.getByTestId('layers-all').click();
  await page.waitForTimeout(50);
  const allPressed = await page.locator('[data-testid^="layer-"]').evaluateAll((buttons) =>
    buttons.every((button) => button.getAttribute('aria-pressed') === 'true'));
  if (!allPressed) throw new Error('All did not enable every draw layer');
  result.actions.push('layers-all');

  await page.getByTestId('layers-flip').click();
  const flippedPressed = await page.locator('[data-testid^="layer-"]').evaluateAll((buttons) =>
    buttons.map((button) => button.getAttribute('aria-pressed')));
  if (flippedPressed.some((value) => value !== 'false')) {
    throw new Error('Flip did not invert the all-on layer state');
  }
  result.actions.push('layers-flip');

  await page.getByTestId('layers-reset').click();
  for (const [key, pressed] of Object.entries(defaultPressed)) {
    const actual = await page.getByTestId(`layer-${key}`).getAttribute('aria-pressed');
    if ((actual === 'true') !== pressed) {
      throw new Error(`Reset did not restore default state for ${key}`);
    }
  }
  result.actions.push('layers-reset');

  if (consoleErrors.length > 0) throw new Error(`Browser console errors: ${consoleErrors.join('; ')}`);
  if (pageErrors.length > 0) throw new Error(`Browser page errors: ${pageErrors.join('; ')}`);
  result.ok = true;
  await fs.writeFile(
    path.join(output, 'draw-layers-journey.json'),
    `${JSON.stringify(result, null, 2)}\n`,
  );
} catch (error) {
  result.ok = false;
  result.error = error instanceof Error ? error.message : String(error);
  result.consoleErrors = consoleErrors;
  result.pageErrors = pageErrors;
  await fs.writeFile(
    path.join(output, 'draw-layers-journey.json'),
    `${JSON.stringify(result, null, 2)}\n`,
  );
  await page.screenshot({
    path: path.join(output, 'viewer-draw-layers-failure.png'),
    fullPage: true,
  }).catch(() => {});
  throw error;
} finally {
  await browser.close();
}
