#!/usr/bin/env node

import fs from 'node:fs/promises';
import path from 'node:path';
import process from 'node:process';
import { chromium } from '@playwright/test';

const PARAMETER_KEYS = [
  'msg_damping',
  'internal_iters',
  'external_iters',
  'gbp_timestep',
  'init_variance',
  'anchor_precision',
  'sigma_dynamics',
  'd_safe',
  'sigma_interrobot',
  'ir_activation_range',
  'ir_decay_alpha',
  'front_damping',
  'v_min',
  'v_max_default',
  'vb_kappa',
  'vb_margin',
  'vb_max_precision',
  'max_accel',
  'max_jerk',
  'max_speed',
];

function option(name, fallback = undefined) {
  const index = process.argv.indexOf(`--${name}`);
  if (index === -1) return fallback;
  return process.argv[index + 1] ?? fallback;
}

async function setRange(locator, value) {
  await locator.evaluate((element, next) => {
    const setter = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value')?.set;
    if (!setter) throw new Error('Range value setter unavailable');
    setter.call(element, String(next));
    element.dispatchEvent(new Event('input', { bubbles: true }));
    element.dispatchEvent(new Event('change', { bubbles: true }));
  }, value);
}

async function readJson(pathname, page) {
  return page.evaluate(async (requestPath) => {
    const response = await fetch(requestPath, { cache: 'no-store' });
    if (!response.ok) throw new Error(`${requestPath} returned ${response.status}`);
    return response.json();
  }, pathname);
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
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const consoleErrors = [];
const pageErrors = [];
const sentCommands = [];

page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));
page.on('websocket', (socket) => {
  socket.on('framesent', (frame) => {
    try {
      const command = JSON.parse(String(frame.payload));
      if (command && typeof command.command === 'string') sentCommands.push(command);
    } catch {}
  });
});

const result = { url, actions: [], sentCommands };

try {
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.locator('[data-testid="viewer-root"][data-ready="true"]').waitFor({ timeout: 20_000 });
  await page.waitForFunction(() => window.__gbpViewer?.ready() === true);

  const initialConfig = await readJson('/api/config', page);
  const defaults = await readJson('/api/config/defaults', page);
  for (const key of PARAMETER_KEYS) {
    const control = page.getByTestId(`tuning-${key}`);
    if (await control.count() !== 1) throw new Error(`Missing tuning control for ${key}`);
    const displayed = Number(await control.inputValue());
    if (Math.abs(displayed - initialConfig[key]) > 1e-6) {
      throw new Error(`${key} displayed ${displayed}, expected simulator value ${initialConfig[key]}`);
    }
  }
  result.initialConfig = initialConfig;
  result.defaults = defaults;
  result.actions.push('initialize-all-sliders-from-api');

  const movingRobot = await page.evaluate(() => {
    const snapshot = window.__gbpViewer.snapshot();
    return [...snapshot.robots].sort((left, right) => Math.abs(right.velocity) - Math.abs(left.velocity))[0] ?? null;
  });
  if (!movingRobot) throw new Error('No moving robot is available for step proof');

  await page.getByTestId('pause-resume').click();
  await page.getByRole('button', { name: 'Resume simulation' }).waitFor();
  await page.waitForTimeout(300);
  const pausedStart = await page.evaluate((robotId) => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
      robot: snapshot.robots.find((candidate) => candidate.robot_id === robotId) ?? null,
    };
  }, movingRobot.robot_id);
  if (!pausedStart.paused || !pausedStart.robot) throw new Error('Simulation did not pause before step');

  const step = page.getByTestId('simulation-step');
  if (await step.isDisabled()) throw new Error('Step is disabled while paused');
  await step.click();
  await page.waitForFunction(
    (start) => {
      const snapshot = window.__gbpViewer.snapshot();
      return snapshot.paused
        && snapshot.metrics.lastFrameAt !== null
        && snapshot.metrics.lastFrameAt > start;
    },
    pausedStart.lastFrameAt,
    { timeout: 5_000 },
  );
  const stepped = await page.evaluate((robotId) => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      paused: snapshot.paused,
      robot: snapshot.robots.find((candidate) => candidate.robot_id === robotId) ?? null,
    };
  }, movingRobot.robot_id);
  if (!stepped.robot) throw new Error('Robot state disappeared after step');
  result.step = { robotId: movingRobot.robot_id, before: pausedStart.robot, after: stepped.robot };
  if (Math.abs(stepped.robot.position_s - pausedStart.robot.position_s) <= 1e-8) {
    throw new Error('Step did not advance the robot position');
  }
  result.actions.push('step-while-paused');

  const pace = page.getByTestId('simulation-pace');
  await setRange(pace, 0.1);
  if (await page.getByTestId('simulation-pace-value').textContent() !== '0.1x') {
    throw new Error('Minimum pace was not displayed');
  }
  await setRange(pace, 10);
  if (await page.getByTestId('simulation-pace-value').textContent() !== '10.0x') {
    throw new Error('Maximum pace was not displayed');
  }
  await setRange(pace, 1);
  result.actions.push('pace-minimum-maximum');

  const damping = page.getByTestId('tuning-msg_damping');
  const nextDamping = Math.abs(initialConfig.msg_damping - 0.6) < 1e-6 ? 0.7 : 0.6;
  await setRange(damping, nextDamping);
  await page.waitForFunction(
    ({ value }) => fetch('/api/config', { cache: 'no-store' })
      .then((response) => response.json())
      .then((config) => Math.abs(config.msg_damping - value) < 1e-6),
    { value: nextDamping },
    { timeout: 5_000 },
  );
  const tunedConfig = await readJson('/api/config', page);
  result.tunedConfig = tunedConfig;
  result.actions.push('live-parameter-update');

  await page.getByTestId('reset-defaults').click();
  await page.waitForFunction(
    () => Promise.all([
      fetch('/api/config', { cache: 'no-store' }).then((response) => response.json()),
      fetch('/api/config/defaults', { cache: 'no-store' }).then((response) => response.json()),
    ]).then(([current, reset]) => JSON.stringify(current) === JSON.stringify(reset)),
    undefined,
    { timeout: 5_000 },
  );
  for (const key of PARAMETER_KEYS) {
    const displayed = Number(await page.getByTestId(`tuning-${key}`).inputValue());
    if (Math.abs(displayed - defaults[key]) > 1e-6) {
      throw new Error(`${key} did not reset to ${defaults[key]}; got ${displayed}`);
    }
  }
  result.actions.push('reset-all-parameters-to-defaults');

  const commands = sentCommands.filter((candidate) => candidate.command !== 'pause' && candidate.command !== 'resume');
  if (!commands.some((command) => command.command === 'step' && command.ticks === 1)) {
    throw new Error('Exact step command was not sent');
  }
  for (const scale of [0.1, 10]) {
    if (!commands.some((command) => command.command === 'set_timescale' && command.scale === scale)) {
      throw new Error(`Exact set_timescale ${scale} command was not sent`);
    }
  }
  const parameterCommands = commands.filter((command) => command.command === 'set_params');
  if (parameterCommands.length < 2) throw new Error('set_params was not sent for tune and reset');
  if (parameterCommands.some((command) => !command.params || Object.keys(command.params).length !== 20)) {
    throw new Error('set_params payload was not a complete GbpConfig');
  }

  await page.getByTestId('pause-resume').click();
  if (consoleErrors.length > 0) throw new Error(`Browser console errors: ${consoleErrors.join('; ')}`);
  if (pageErrors.length > 0) throw new Error(`Browser page errors: ${pageErrors.join('; ')}`);
  await page.screenshot({ path: path.join(output, 'controls.png'), fullPage: true });
  result.ok = true;
  await fs.writeFile(
    path.join(output, 'controls-journey.json'),
    `${JSON.stringify(result, null, 2)}\n`,
  );
} catch (error) {
  result.ok = false;
  result.error = error instanceof Error ? error.message : String(error);
  result.consoleErrors = consoleErrors;
  result.pageErrors = pageErrors;
  result.sentCommands = sentCommands;
  await fs.writeFile(
    path.join(output, 'controls-journey.json'),
    `${JSON.stringify(result, null, 2)}\n`,
  );
  await page.screenshot({ path: path.join(output, 'controls-failure.png'), fullPage: true }).catch(() => {});
  throw error;
} finally {
  await browser.close();
}
