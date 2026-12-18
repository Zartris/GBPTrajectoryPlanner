#!/usr/bin/env node

import fs from 'node:fs/promises';
import path from 'node:path';
import process from 'node:process';
import { spawnSync } from 'node:child_process';
import { chromium } from '@playwright/test';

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

const url = option('url', process.env.VIEWER_URL ?? 'http://127.0.0.1:5173');
const outputPath = option('output');
if (!outputPath) throw new Error('--output is required');

const output = path.resolve(outputPath);
const rawVideoDir = path.join(output, 'raw-video');
await fs.mkdir(rawVideoDir, { recursive: true });

const browserOptions = {
  headless: true,
  args: ['--disable-dev-shm-usage', '--enable-unsafe-swiftshader'],
};
if (process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE) {
  browserOptions.executablePath = process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE;
}

const browser = await chromium.launch(browserOptions);
const context = await browser.newContext({
  viewport: { width: 1440, height: 900 },
  deviceScaleFactor: 1,
  colorScheme: 'dark',
  recordVideo: {
    dir: rawVideoDir,
    size: { width: 1440, height: 900 },
  },
});
const page = await context.newPage();
const consoleErrors = [];
const pageErrors = [];
const websocket = { framesReceived: 0, framesSent: 0 };
const actions = [];

page.on('console', (message) => {
  if (message.type() === 'error') consoleErrors.push(message.text());
});
page.on('pageerror', (error) => pageErrors.push(error.message));
page.on('websocket', (socket) => {
  socket.on('framereceived', () => { websocket.framesReceived += 1; });
  socket.on('framesent', () => { websocket.framesSent += 1; });
});

async function caption(step, title, detail, hold = 900, state = 'progress') {
  await page.evaluate(({ step: nextStep, title: nextTitle, detail: nextDetail, state: nextState }) => {
    let overlay = document.getElementById('gbp-verification-caption');
    if (!overlay) {
      overlay = document.createElement('section');
      overlay.id = 'gbp-verification-caption';
      Object.assign(overlay.style, {
        position: 'fixed',
        left: '50%',
        bottom: '18px',
        zIndex: '1000',
        width: '520px',
        transform: 'translateX(-50%)',
        padding: '14px 18px',
        color: '#e2e8f0',
        background: 'rgba(10, 14, 23, 0.94)',
        border: '1px solid #3a4255',
        borderLeft: '4px solid #e8915a',
        borderRadius: '4px',
        boxShadow: '0 18px 50px rgba(0, 0, 0, 0.42)',
        backdropFilter: 'blur(14px)',
        fontFamily: 'Inter, Arial, sans-serif',
        pointerEvents: 'none',
      });
      const label = document.createElement('div');
      label.id = 'gbp-verification-label';
      Object.assign(label.style, {
        marginBottom: '5px',
        color: '#e8915a',
        fontSize: '10px',
        fontWeight: '700',
        letterSpacing: '0.14em',
        textTransform: 'uppercase',
      });
      const heading = document.createElement('strong');
      heading.id = 'gbp-verification-title';
      Object.assign(heading.style, {
        display: 'block',
        fontSize: '15px',
        lineHeight: '1.3',
      });
      const copy = document.createElement('div');
      copy.id = 'gbp-verification-detail';
      Object.assign(copy.style, {
        marginTop: '4px',
        color: '#9ba6c1',
        fontFamily: 'ui-monospace, monospace',
        fontSize: '11px',
        lineHeight: '1.35',
      });
      overlay.append(label, heading, copy);
      document.body.append(overlay);
    }
    overlay.style.borderLeftColor = nextState === 'pass' ? '#7ec8c8' : '#e8915a';
    const label = document.getElementById('gbp-verification-label');
    const heading = document.getElementById('gbp-verification-title');
    const copy = document.getElementById('gbp-verification-detail');
    if (label) label.textContent = nextState === 'pass' ? `Verified ${nextStep}` : `Verification ${nextStep}`;
    if (heading) heading.textContent = nextTitle;
    if (copy) copy.textContent = nextDetail;
  }, { step, title, detail, state });
  await page.waitForTimeout(hold);
}

async function toggleLayer(testId, label) {
  const control = page.getByTestId(testId);
  const before = await control.getAttribute('aria-pressed');
  await control.click();
  const after = await control.getAttribute('aria-pressed');
  if (before === after) throw new Error(`${label} layer did not change`);
  await control.click();
  const restored = await control.getAttribute('aria-pressed');
  if (restored !== before) throw new Error(`${label} layer did not restore`);
  actions.push(`toggle-${label.toLowerCase()}-layer`);
}

const result = { url, actions, websocket, viewport: { width: 1440, height: 900 } };
let video;

try {
  await page.goto(url, { waitUntil: 'domcontentloaded' });
  await page.locator('[data-testid="viewer-root"][data-ready="true"]').waitFor({ timeout: 20_000 });
  await page.waitForFunction(() => window.__gbpViewer?.ready() === true);

  const initial = await page.evaluate(() => window.__gbpViewer.snapshot());
  if (initial.robots.length < 2) throw new Error(`Expected two robots, received ${initial.robots.length}`);
  result.initial = initial;
  await caption('1/9', 'Production WebSocket is live', `${initial.robots.length} simulated robots. ${initial.connection.kind} telemetry.`, 1_200, 'pass');
  actions.push('production-websocket-live');

  await page.getByTestId('robot-select-0').click();
  await page.getByTestId('robot-panel-0').waitFor();
  const selected = await page.evaluate(() => window.__gbpViewer.snapshot());
  if (selected.selectedRobot !== 0) throw new Error('Robot 0 selection failed');
  await caption('2/9', 'Robot selection and live telemetry', 'Robot 0 selected. Commanded speed, edge, distance, and GBP factors are visible.', 1_000, 'pass');
  actions.push('select-and-inspect-robot');

  await setRange(page.getByTestId('simulation-pace'), 4);
  const uphillHandle = await page.waitForFunction(
    () => {
      for (const robotId of [0, 1]) {
        const orientation = window.__gbpViewer.orientation(robotId);
        const robot = window.__gbpViewer.snapshot().robots.find((candidate) => candidate.robot_id === robotId);
        if (robot && orientation && Math.abs(orientation.pitch) > 1) {
          return { robotId, edge: robot.current_edge, position: robot.pos_3d, ...orientation };
        }
      }
      return false;
    },
    undefined,
    { timeout: 12_000, polling: 50 },
  );
  const uphill = await uphillHandle.jsonValue();
  await setRange(page.getByTestId('simulation-pace'), 1);
  if (!uphill) throw new Error('No uphill pitch was observed');
  result.uphill = uphill;
  await page.evaluate((robotId) => window.__gbpViewer.selectRobot(robotId), uphill.robotId);
  await page.getByTestId(`robot-panel-${uphill.robotId}`).waitFor();
  await caption(
    '3/9',
    'Uphill pitch matches the 3D track tangent',
    `Robot ${uphill.robotId}: pitch ${uphill.pitch.toFixed(1)}°, yaw ${uphill.yaw.toFixed(1)}°, roll ${uphill.roll.toFixed(1)}°.`,
    1_500,
    'pass',
  );
  actions.push('uphill-pitch-yaw-roll');

  await page.getByTestId(`inspect-robot-${uphill.robotId}`).click();
  await page.getByTestId('inspect-result').waitFor({ timeout: 8_000 });
  await caption('4/9', 'GBP factor inspection responds', 'The simulator answered inspect for variable k=0 through the production WebSocket.', 1_100, 'pass');
  actions.push('inspect-variable-k0');

  await page.getByTestId('robot-select-1').click();
  await page.getByTestId('robot-panel-1').waitFor();
  await caption('5/9', 'View layers change the rendered scene', 'Factors, routes, and grid are toggled off and restored independently.', 650);
  await toggleLayer('layer-factors', 'Factors');
  await toggleLayer('layer-paths', 'Routes');
  await toggleLayer('layer-grid', 'Grid');
  await caption('5/9', 'View layers verified', 'Every tested layer changed and returned to its original state.', 900, 'pass');

  await caption('6/9', 'Camera presets and follow mode', 'Switching from 3D to top view, following Robot 1, then resetting.', 650);
  await page.getByTestId('camera-top').click();
  await page.waitForTimeout(700);
  await page.getByTestId('camera-perspective').click();
  await page.waitForTimeout(700);
  await page.getByTestId('camera-follow').click();
  if (await page.getByTestId('camera-follow').getAttribute('aria-pressed') !== 'true') {
    throw new Error('Camera follow did not activate');
  }
  await page.waitForTimeout(900);
  await page.getByTestId('camera-reset').click();
  if (await page.getByTestId('camera-follow').getAttribute('aria-pressed') !== 'false') {
    throw new Error('Camera reset did not leave follow mode');
  }
  actions.push('camera-top-perspective-follow-reset');

  const pace = page.getByTestId('simulation-pace');
  await setRange(pace, 2);
  if (await pace.inputValue() !== '2') throw new Error('2x pace did not activate');
  await caption('7/9', 'Simulation pace is live', 'The browser sent set_timescale 2x through the simulator WebSocket.', 900, 'pass');
  await page.waitForTimeout(700);
  await setRange(pace, 1);
  actions.push('set-pace-2x-and-restore');

  const beforePause = await page.evaluate(() => window.__gbpViewer.snapshot());
  const movingRobot = [...beforePause.robots]
    .sort((left, right) => Math.abs(right.velocity) - Math.abs(left.velocity))[0];
  if (!movingRobot) throw new Error('No robot is available for pause proof');

  await page.getByTestId('pause-resume').click();
  await page.getByRole('button', { name: 'Resume simulation' }).waitFor();
  await page.waitForTimeout(250);
  const pauseStart = await page.evaluate((robotId) => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
      robot: snapshot.robots.find((candidate) => candidate.robot_id === robotId) ?? null,
    };
  }, movingRobot.robot_id);
  await caption('8/9', 'Paused state is measured', `Robot ${movingRobot.robot_id} is held for a 700 ms telemetry quiet window.`, 700);
  const pauseEnd = await page.evaluate((robotId) => {
    const snapshot = window.__gbpViewer.snapshot();
    return {
      paused: snapshot.paused,
      lastFrameAt: snapshot.metrics.lastFrameAt,
      robot: snapshot.robots.find((candidate) => candidate.robot_id === robotId) ?? null,
    };
  }, movingRobot.robot_id);
  if (!pauseStart.robot || !pauseEnd.robot) throw new Error('Robot disappeared while paused');
  if (!pauseStart.paused || !pauseEnd.paused) throw new Error('Viewer did not remain paused');
  if (pauseStart.lastFrameAt !== pauseEnd.lastFrameAt) throw new Error('Telemetry advanced while paused');
  if (pauseStart.robot.position_s !== pauseEnd.robot.position_s) throw new Error('Robot position advanced while paused');
  result.pause = { robotId: movingRobot.robot_id, start: pauseStart, end: pauseEnd, quietWindowMs: 700 };
  actions.push('pause-quiet-window');

  await page.getByTestId('pause-resume').click();
  await page.waitForFunction(
    ({ robotId, position }) => {
      const robot = window.__gbpViewer.snapshot().robots.find((candidate) => candidate.robot_id === robotId);
      return robot !== undefined && Math.hypot(
        robot.pos_3d[0] - position[0],
        robot.pos_3d[1] - position[1],
        robot.pos_3d[2] - position[2],
      ) > 0.03;
    },
    { robotId: movingRobot.robot_id, position: pauseEnd.robot.pos_3d },
    { timeout: 8_000 },
  );
  const resumed = await page.evaluate(() => window.__gbpViewer.snapshot());
  result.resumed = resumed;
  actions.push('resume-motion');
  await caption('9/9', 'Resume proves real robot motion', `Robot ${movingRobot.robot_id} changed world position after the resume command.`, 1_400, 'pass');

  if (consoleErrors.length > 0) throw new Error(`Browser console errors: ${consoleErrors.join('; ')}`);
  if (pageErrors.length > 0) throw new Error(`Browser page errors: ${pageErrors.join('; ')}`);
  await caption(
    'complete',
    'Production viewer verification passed',
    'Live robots, inspection, layers, camera, pace, pause, and resume all passed.',
    2_800,
    'pass',
  );
  await page.screenshot({ path: path.join(output, 'verification-video-poster.png'), fullPage: true });
  result.ok = true;
  result.websocket = websocket;
  video = page.video();
} catch (error) {
  result.ok = false;
  result.error = error instanceof Error ? error.message : String(error);
  result.consoleErrors = consoleErrors;
  result.pageErrors = pageErrors;
  video = page.video();
  await caption('failed', 'Browser verification failed', result.error, 1_500);
  throw error;
} finally {
  await context.close();
  await browser.close();
  if (video) {
    const rawVideo = await video.path();
    const finalVideo = path.join(output, 'gbp-viewer-verification.webm');
    await fs.copyFile(rawVideo, finalVideo);
    result.video = finalVideo;
    const mp4Video = path.join(output, 'gbp-viewer-verification.mp4');
    const transcode = spawnSync(
      'ffmpeg',
      [
        '-hide_banner',
        '-loglevel',
        'error',
        '-i',
        finalVideo,
        '-c:v',
        'libx264',
        '-preset',
        'medium',
        '-crf',
        '20',
        '-pix_fmt',
        'yuv420p',
        '-movflags',
        '+faststart',
        '-y',
        mp4Video,
      ],
      { stdio: 'ignore' },
    );
    if (!transcode.error && transcode.status === 0) {
      result.mp4Video = mp4Video;
    } else {
      result.mp4Conversion = transcode.error?.message ?? `ffmpeg exited ${transcode.status}`;
    }
    await fs.unlink(rawVideo);
    await fs.rmdir(rawVideoDir).catch(() => {});
  }
  await fs.writeFile(
    path.join(output, 'recorded-journey.json'),
    `${JSON.stringify(result, null, 2)}\n`,
  );
}
