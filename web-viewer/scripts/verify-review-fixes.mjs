#!/usr/bin/env node

import process from 'node:process';
import { chromium } from '@playwright/test';

function option(name, fallback = undefined) {
  const index = process.argv.indexOf(`--${name}`);
  if (index === -1) return fallback;
  return process.argv[index + 1] ?? fallback;
}

const url = option('url', process.env.VIEWER_URL ?? 'http://127.0.0.1:5173');
const browserOptions = {
  headless: true,
  args: ['--disable-dev-shm-usage', '--enable-unsafe-swiftshader'],
};
if (process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE) {
  browserOptions.executablePath = process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE;
}

function overlaps(left, right) {
  return left.x < right.x + right.width
    && left.x + left.width > right.x
    && left.y < right.y + right.height
    && left.y + left.height > right.y;
}

const browser = await chromium.launch(browserOptions);
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const consoleErrors = [];
const pageErrors = [];
page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));

const result = {
  url,
  checks: [],
};

try {
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.waitForFunction(() => window.__gbpViewer?.ready() === true, undefined, {
    timeout: 20_000,
  });

  await page.getByTestId('debug-monitor-enabled').check();
  await page.getByTestId('debug-monitor-interval').fill('0.05');
  await page.waitForFunction(() => (
    document.querySelector('[data-testid="debug-monitor-interval"]')?.value === '0.5'
  ));
  const savedInterval = await page.evaluate(() => (
    JSON.parse(localStorage.getItem('gbp-viewer-addons-v1')).debugMonitor.intervalSecs
  ));
  if (savedInterval !== 0.5) {
    throw new Error(`Debug interval was persisted as ${savedInterval}, expected 0.5`);
  }
  await page.waitForTimeout(100);
  const debugSnapshotCount = await page.evaluate(() => (
    window.__gbpViewer
      .snapshot()
      .logs
      .filter((entry) => entry.source === 'debug' && Array.isArray(entry.details?.robots))
      .length
  ));
  await page.waitForFunction(
    (count) => window.__gbpViewer
      .snapshot()
      .logs
      .filter((entry) => entry.source === 'debug' && Array.isArray(entry.details?.robots))
      .length > count,
    debugSnapshotCount,
    { timeout: 2_000 },
  );
  const debugSnapshots = await page.evaluate(() => window.__gbpViewer
    .snapshot()
    .logs
    .filter((entry) => entry.source === 'debug' && Array.isArray(entry.details?.robots))
    .slice(-2)
    .map((entry) => entry.timestamp));
  const intervalMs = debugSnapshots[1] - debugSnapshots[0];
  if (debugSnapshots.length < 2 || intervalMs < 450) {
    throw new Error(`Debug monitor snapshots were only ${intervalMs}ms apart`);
  }
  result.debugInterval = { savedInterval, measuredIntervalMs: intervalMs };
  result.checks.push('debug-interval-clamped');

  await page.getByTestId('robot-select-0').click();
  await page.getByTestId('robot-panel-0').waitFor();
  for (const viewport of [
    { name: 'laptop', width: 1024, height: 768 },
    { name: 'mobile', width: 390, height: 844 },
  ]) {
    await page.setViewportSize(viewport);
    const addon = await page.getByTestId('addon-panel').boundingBox();
    const inspector = await page.getByTestId('robot-panel-0').boundingBox();
    if (!addon || !inspector) throw new Error(`${viewport.name} panel bounds are unavailable`);
    if (overlaps(addon, inspector)) {
      throw new Error(
        `Add-on panel overlaps robot inspector at ${viewport.width}x${viewport.height}`,
      );
    }
    result[viewport.name] = { addon, inspector };
  }
  result.checks.push('responsive-panels-do-not-overlap');

  const beforeDisconnect = await page.evaluate(() => window.__gbpViewer.snapshot());
  if (beforeDisconnect.robots.length < 2) {
    throw new Error('Expected multiple robots before testing disconnect state clearing');
  }
  await page.evaluate(() => window.__gbpViewer.disconnect());
  await page.waitForFunction(() => {
    const snapshot = window.__gbpViewer.snapshot();
    return snapshot.connection.kind === 'offline'
      && snapshot.robots.length === 0
      && snapshot.selectedRobot === null
      && snapshot.inspect === null;
  });
  const disconnected = await page.evaluate(() => window.__gbpViewer.snapshot());
  result.disconnect = {
    robotsBefore: beforeDisconnect.robots.length,
    robotsAfter: disconnected.robots.length,
    selectedRobot: disconnected.selectedRobot,
  };
  result.checks.push('disconnect-clears-stale-robots');

  await page.evaluate(() => window.__gbpViewer.reconnect());
  await page.waitForFunction(() => window.__gbpViewer.ready() === true, undefined, {
    timeout: 20_000,
  });
  result.reconnect = await page.evaluate(() => ({
    robots: window.__gbpViewer.snapshot().robots.length,
    selectedRobot: window.__gbpViewer.snapshot().selectedRobot,
  }));
  result.checks.push('production-reconnect');

  if (consoleErrors.length > 0) throw new Error(`Browser console errors: ${consoleErrors.join('; ')}`);
  if (pageErrors.length > 0) throw new Error(`Browser page errors: ${pageErrors.join('; ')}`);
  result.ok = true;
  process.stdout.write(`${JSON.stringify(result, null, 2)}\n`);
} finally {
  await browser.close();
}
