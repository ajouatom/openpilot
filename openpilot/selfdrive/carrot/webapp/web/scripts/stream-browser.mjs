// Real publisher -> isolated reader -> HTTP process -> Chromium. No request mocks.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { constants, tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';
import { verifyNavi } from './navi-browser.mjs';
import { startRoad } from './road-browser.mjs';
import { encodeRoad } from '../../integration-tests/road-pictures.mjs';
import { chromium } from 'playwright-core';
import { stageStatic } from '../../deploy/static.mjs';
import { labels } from '../apps/web/src/device/system/labels.ts';

const [publisher, collector, host, naviPublisher, naviCollector] = process.argv.slice(2).map(path => resolve(path));
const prefix = process.env.OPENPILOT_PREFIX;
assert.match(prefix, /^cw-test-[A-Za-z0-9]+$/);
delete process.env.OPENPILOT_PREFIX;
const queueEnv = { ...process.env, OPENPILOT_PREFIX: prefix };
const cwd = mkdtempSync(join(tmpdir(), 'carrot-stream-'));
const children = new Set();
function launch(file, args = [], env = process.env) {
  const child = spawn(file, args, { cwd, env, stdio: ['pipe', 'pipe', 'inherit'] });
  children.add(child);
  child.once('exit', () => children.delete(child));
  const lines = createInterface({ input: child.stdout })[Symbol.asyncIterator]();
  const read = async command => {
    if (command) child.stdin.write(command + '\n');
    const line = await lines.next();
    assert.ok(!line.done, file + ' closed before responding');
    return line.value.trim();
  };
  return { child, read };
}

async function attach(binary = collector, ...modes) {
  // The receiver alone ignores late notifications during queue detach.
  const reader = launch('bash', ['-c', 'trap "" USR2; exec "$@"', 'collector', binary, ...modes], queueEnv);
  assert.equal(await reader.read(), 'ready');
  return async (crash = false) => {
    const done = once(reader.child, 'exit', { signal: AbortSignal.timeout(5000) });
    if (crash) reader.child.kill('SIGKILL');
    else reader.child.stdin.end();
    assert.deepEqual(await done, crash ? [null, 'SIGKILL'] : [0, null]);
    return reader.child.pid;
  };
}

const road = await startRoad();
let browser;
try {
  mkdirSync(join(cwd, 'params/d'), { recursive: true });
  mkdirSync(join(cwd, 'data/state'), { recursive: true });
  // The stopped Vision screen has no readings. The motion panel shows what the stream carries.
  const preferences = join(cwd, 'data/state/web_settings.json');
  writeFileSync(preferences, JSON.stringify({
    carrot_navi_vertical_mode: 'area_1', carrot_navi_vertical_area_1: 'drive_insights',
  }));
  stageStatic(cwd);
  const server = join(cwd, 'stream_host');
  copyFileSync(host, server);
  let http = launch(server, [String(road.port)]);
  let base = await http.read();
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  // Linux may install its own thread signals lazily. Check exactly msgq's SIGUSR2.
  function notificationPolicy(pid) {
    const status = readFileSync('/proc/' + pid + '/status', 'utf8');
    const bit = 1n << BigInt(constants.signals.SIGUSR2 - 1);
    const masks = [...status.matchAll(/^Sig(?:Ign|Cgt):\s+([0-9a-f]+)$/gm)];
    assert.equal(masks.length, 2);
    return masks.map(([, mask]) => Boolean(BigInt('0x' + mask) & bit));
  }
  const original = notificationPolicy(http.child.pid);
  const { read: send } = launch(publisher, [], queueEnv);
  assert.equal(await send(), 'ready');
  const [taken, empty] = ['1', '0'].map(count => Array(13).fill(count).join(' '));
  let detach = await attach();
  assert.equal(await send('slots'), taken);

  browser = await chromium.launch({
    channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME,
    args: ['--disable-features=WebRtcHideLocalIpsWithMdns'],
  });
  const page = await browser.newPage({ locale: 'ko-KR', viewport: { width: 409, height: 805 } });
  page.setDefaultTimeout(8500);
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  const topics = [];
  page.on('websocket', ws => topics.push(new URL(ws.url()).searchParams.get('topics')));
  const device = page.waitForEvent('websocket', ws => ws.url().endsWith('?topics=jobs,deviceState'));
  await page.goto(base + '/system?panel=info');
  const socket = await device;
  const t = labels[await page.locator('html').getAttribute('lang')];
  const field = (name, text) => page.locator('[data-field="' + name + '"]').getByText(text, { exact: true }).waitFor();
  await field('state', t.unavailable);
  // Observe all topics from a second client without changing the app's own subscription.
  const nativeTopics = ['carState', 'controlsState', 'deviceState', 'roadCameraState', 'liveCalibration',
    'uiDebug', 'selfdriveState', 'carrotMan', 'modelV2', 'radarState', 'carControl', 'longitudinalPlan', 'accelerometer'];
  const features = await page.evaluate(names => new Promise((resolve, reject) => {
    const stream = new WebSocket('/api/v1/stream?topics=' + names.join(','));
    let supported;
    window.samples = [];
    stream.onerror = () => reject(Error('stream connection failed'));
    stream.onmessage = ({ data }) => {
      const frame = JSON.parse(data);
      if (frame.kind === 'hello') supported = frame.supported_features;
      if (frame.kind === 'snapshot') resolve(supported);
      if (frame.states) window.samples.push(...frame.states);
    };
  }), nativeTopics);
  assert.deepEqual(features, ['jobs', ...nativeTopics]);
  await send('truncated');
  await send('future');
  await send('old');
  await field('state', t.stale);
  await send('invalid');
  await field('state', t.invalid);
  await field('memory_usage_percent', t.missing);
  const stamp = await send('live');
  await field('state', t.live);
  await field('memory_usage_percent', '68%');
  await field('cpu_temp_c', '51.5 °C');
  await field('free_space_percent', '37.5%');
  await send('duplicate');
  await page.waitForFunction(stamp => window.samples.some(s => s.source_monotonic_time === stamp && s.stale), stamp);
  const frames = await page.evaluate(() => window.samples);
  const live = frames.filter(s => s.source_monotonic_time === stamp && s.payload);
  assert.equal(live.find(s => s.topic === 'carState')?.payload.vEgo, 12.5);
  assert.equal(live.find(s => s.topic === 'controlsState')?.payload.curvature, -0.125);
  assert.equal(live.find(s => s.topic === 'deviceState')?.payload.memoryUsagePercent, 68);
  const frame = live.find(s => s.topic === 'roadCameraState')?.payload;
  assert.equal(frame?.frameId, 42);
  assert.equal(BigInt(frame.timestampEof) - BigInt(frame.timestampSof), 10_000_000n);
  assert.deepEqual(live.find(s => s.topic === 'liveCalibration')?.payload,
    { calibrated: true, rpyCalib: [0.01, -0.02, 0.03] });
  assert.deepEqual(live.find(s => s.topic === 'uiDebug')?.payload, { recording: true });
  assert.deepEqual(live.find(s => s.topic === 'selfdriveState')?.payload, { alert: 6, enabled: true, promptSequence: 0, gap: 1 });
  assert.equal(live.find(s => s.topic === 'carrotMan')?.payload.countdown, 4);
  const model = live.find(s => s.topic === 'modelV2')?.payload;
  assert.deepEqual([model?.frameId, model?.laneLines.length, model?.roadEdges.length], [42, 4, 2]);
  assert.ok(model.path.x.length > 20 && model.path.x.length <= 40);
  assert.deepEqual(live.find(s => s.topic === 'radarState')?.payload,
    { leadOne: { dRel: 32, yRel: 0.5, vLead: 12, vLat: 0, radar: true, trackId: 7 }, leadTwo: null, tracks: [] });
  assert.deepEqual(live.find(s => s.topic === 'carControl')?.payload, { latActive: true, longActive: true });
  assert.equal(live.find(s => s.topic === 'longitudinalPlan')?.payload.cruiseTargetKph, 80);
  assert.deepEqual(live.find(s => s.topic === 'accelerometer')?.payload, { acceleration: [-0.5, -0, -9.75], shake: 0 });
  assert.ok(frames.every(s => BigInt(s.source_monotonic_time) <= BigInt(stamp)));
  assert.ok(frames.every(s => s.valid && !s.stale || s.payload === null));
  const runtime = async () => (await (await page.request.get(base + '/api/v1/system/status')).json()).runtime;
  assert.equal((await runtime()).memory_usage_percent, 68);
  const uncalibrated = await send('uncalibrated');
  await page.waitForFunction(stamp => window.samples.some(s => s.source_monotonic_time === stamp
    && s.topic === 'liveCalibration' && s.payload?.calibrated === false), uncalibrated);
  const killed = await detach(true);
  assert.equal(await send('reap ' + killed), 'reclaimed');
  assert.equal(await send('slots'), empty);
  await field('state', t.stale);
  await field('cpu_temp_c', t.missing);
  assert.equal((await runtime()).state, 'stale');

  detach = await attach();
  assert.equal(await send('slots'), taken);
  const zero = await send('zero');
  await page.waitForFunction(stamp => {
    const payload = topic => window.samples.find(s => s.source_monotonic_time === stamp && s.topic === topic)?.payload;
    const state = payload('selfdriveState');
    return payload('uiDebug')?.recording === false && state?.enabled === false && state.alert === 0
      && state.promptSequence === 0 && payload('carrotMan')?.countdown === 0;
  }, zero);
  await field('memory_usage_percent', '0%');
  assert.equal((await runtime()).memory_usage_percent, 0);
  const closed = socket.waitForEvent('close', { timeout: 5000 });
  await page.keyboard.press('Escape');
  await page.getByRole('dialog').waitFor({ state: 'hidden' });
  assert.equal(socket.isClosed(), false);
  const driving = 'jobs,carState,controlsState,roadCameraState,liveCalibration,modelV2,radarState,carControl,longitudinalPlan,selfdriveState,carrotMan,deviceState';
  const drive = page.waitForEvent('websocket', ws => ws.url().endsWith('?topics=' + driving));
  await page.locator('nav a[href="/drive"]:visible').click();
  const [, active] = await Promise.all([closed, drive]);
  // Keep publishing until the browser observes the short-lived signals together.
  async function publishing(command, check, ms = 25) {
    let running = true;
    const publish = (async () => {
      while (running) {
        const next = delay(ms);
        await send(command);
        await next;
      }
    })();
    try {
      await check();
    } finally {
      running = false;
      await publish;
    }
  }
  function observe(command, expected) {
    return publishing(command, () => page.waitForFunction(values => Object.entries(values).every(([key, value]) =>
      document.querySelector('.drive-insights__metric[data-channel=' + key + 'Series] strong')?.textContent === value), expected));
  }
  await observe('live', { speed: '45 km/h', steer: '15.5 °', gap: '2.6 s' });
  await page.locator('.drive-insights__metrics').waitFor({ state: 'hidden' });
  await observe('zero', { speed: '0 km/h', steer: '0 °', gap: '- s' });
  const jobs = page.waitForEvent('websocket', ws => ws.url().endsWith('?topics=jobs'));
  const left = active.waitForEvent('close');
  await page.locator('nav a[href="/logs"]:visible').click();
  await Promise.all([left, jobs]);
  assert.deepEqual(topics, ['jobs,deviceState', nativeTopics.join(','), driving, 'jobs']);
  await page.goto(base + '/system?panel=info');
  await field('memory_usage_percent', '0%');
  await page.close();
  rmSync(preferences);
  await road.verify(browser, base, publishing);
  await detach();
  assert.equal(await send('slots'), empty);
  // The server's own road video, from the encoder's queue to the readings on the picture.
  async function verifyRoadVideo() {
    const stopped = once(http.child, 'exit');
    http.child.kill();
    await stopped;
    for (const name of ['capture.sock', 'navi.sock']) rmSync(join(cwd, name), { force: true });
    http = launch(server, ['road']);
    base = await http.read();
    const size = bytes => {
      const head = Buffer.alloc(4);
      head.writeUInt32BE(bytes.length);
      return head;
    };
    writeFileSync(join(cwd, 'road.bin'), Buffer.concat(encodeRoad(964, 604, 3)
      .flatMap(({ config, data }) => [size(config), config, size(data), data])));
    assert.equal(await send('video ' + join(cwd, 'road.bin')), 'ready');
    for (const name of ['CarrotVisionEnabled', 'IsOnroad']) writeFileSync(join(cwd, 'params/d', name), '1');
    const detach = await attach();
    const detachRoad = await attach(collector, '--road');
    const viewers = async expected => {
      for (let i = 0; i < 100 && await send('viewers') !== expected; i++) await delay(100);
      assert.equal(await send('viewers'), expected);
    };
    await viewers('0');
    const page = await browser.newPage({ locale: 'ko-KR', viewport: { width: 844, height: 390 } });
    page.setDefaultTimeout(8500);
    await page.goto(base + '/drive');
    await publishing('exposure', async () => {
      await page.locator('.drive-road__start').click();
      await page.waitForFunction(() => document.querySelector('video.drive-road__video')?.videoWidth === 964);
      await page.locator('.drive-stage[data-phase=live] .chud-t-speed').filter({ hasText: /^45$/ }).waitFor();
      await page.waitForFunction(() => Number(document.querySelector('.drive-road__overlay')?.dataset.shapes) >= 7);
    }, 50);
    await viewers('1');
    await page.close();
    // Nobody watches: the reader leaves the queue, and so does the request to encode.
    await viewers('0');
    assert.equal(readFileSync(join(cwd, 'params/d/CarrotVisionActive'), 'utf8'), '0');
    await detachRoad();

    // The driver camera of a parked car, until its ignition is on.
    writeFileSync(join(cwd, 'params/d/IsOnroad'), '0');
    assert.equal(await send('cabin ' + join(cwd, 'road.bin')), 'ready');
    const detachCabin = await attach(collector, '--cabin');
    const events = [];
    const kinds = new Set();
    const watcher = new WebSocket(base.replace('http', 'ws') + '/api/v1/system/driver-camera/video', { headers: { Origin: base } });
    watcher.binaryType = 'arraybuffer';
    watcher.onmessage = ({ data }) => {
      watcher.send('');
      if (typeof data === 'string') events.push(JSON.parse(data).status);
      else kinds.add(new Uint8Array(data)[0]);
    };
    const reaches = async (command, status, pictures = 0) => {
      for (let i = 0; i < 160 && (events.at(-1) !== status || kinds.size < pictures); i++) {
        await send(command);
        await delay(50);
      }
      assert.equal(events.at(-1), status);
    };
    const view = () => readFileSync(join(cwd, 'params/d/IsDriverViewEnabled'), 'utf8');
    await reaches('parked', 'live', 3);
    assert.deepEqual([...kinds].sort(), [1, 2, 3]);
    assert.equal(view(), '1');
    assert.equal(await send('cabin-viewers'), '1 1');
    await reaches('ignition', 'onroad');
    assert.equal(view(), '0');
    watcher.close();
    await detachCabin();
    await detach();
    assert.equal(await send('slots'), empty);
  }
  await verifyRoadVideo();
  writeFileSync(preferences, JSON.stringify({
    carrot_navi_horizontal_mode: 'split', carrot_navi_vertical_mode: 'split',
  }));
  const { read: sendNavi } = launch(naviPublisher, [], queueEnv);
  assert.equal(await sendNavi(), 'ready');
  const detachNavi = await attach(naviCollector);
  await verifyNavi(browser, base, sendNavi, active => {
    writeFileSync(join(cwd, 'params/d/ClusterHud'), active ? '1' : '0');
  });
  await detachNavi();
  assert.deepEqual(notificationPolicy(http.child.pid), original);
  assert.deepEqual(errors, []);
  console.log('Isolated msgq → collector → HTTP/WS → Chromium passed: 12 topics, clocks, TTL, restart, slots, signals, shared jobs subscription, the road video with its readings, and the driver camera');
} finally {
  road.close();
  await browser?.close();
  await Promise.all([...children].map(child => {
    const done = once(child, 'exit');
    child.kill();
    return done;
  }));
  rmSync(cwd, { recursive: true, force: true });
}
