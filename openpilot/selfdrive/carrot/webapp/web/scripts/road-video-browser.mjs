// Carrot Vision over failing links: a sample camera program -> server -> WebSocket -> Chrome.
// What is drawn, and with which picture, is checked by vision-screen-browser.mjs.
//   node road-video-browser.mjs <Linux path of stream_host>      with sample_vision beside it
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { connect, createServer } from 'node:net';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { roadCopy } from '../apps/web/src/device/drive/road-copy.ts';
import { labels } from '../apps/web/src/device/stock/labels.ts';
import { stockTrial } from './stock-browser.mjs';

const vehicle = fileURLToPath(new URL('../../integration-tests/road-vehicle.mjs', import.meta.url));
const t = roadCopy.ko;

/** A link with little room for waiting data, like a radio. */
async function openLink(target) {
  const link = { up: true, kbps: Infinity, cut() { for (const pair of pairs) pair.end(); } };
  const pairs = new Set();
  const own = () => '127.0.0.1:' + server.address().port;
  const server = createServer(client => {
    const host = connect({ port: target, host: '127.0.0.1', highWaterMark: 4096 });
    client.setNoDelay(true);
    let credit = 0;
    let last = performance.now();
    const down = [];
    const up = [];
    function pump() {
      const now = performance.now();
      credit = Math.min(8000, credit + (now - last) * link.kbps / 8);
      last = now;
      if (!link.up) return;
      for (const bytes of up.splice(0)) host.write(bytes);
      while (down.length && credit > 0) {
        credit -= down[0].length;
        client.write(down.shift());
      }
      if (!down.length) host.resume();
    }
    // The server accepts its own address only. Both have five digits.
    client.on('data', bytes => {
      up.push(Buffer.from(bytes.toString('latin1').replaceAll(own(), '127.0.0.1:' + target), 'latin1'));
      pump();
    });
    host.on('data', bytes => { down.push(bytes); host.pause(); pump(); });
    const timer = setInterval(pump, 5);
    const pair = { end() { clearInterval(timer); pairs.delete(pair); client.destroy(); host.destroy(); } };
    pairs.add(pair);
    for (const socket of [client, host]) socket.on('close', pair.end).on('error', pair.end);
  });
  do {
    if (server.listening) await new Promise(done => server.close(done));
    server.listen(0, '127.0.0.1');
    await once(server, 'listening');
  } while (server.address().port < 10000);
  link.base = 'http://' + own();
  link.close = () => { link.cut(); server.close(); };
  return link;
}

const command = [process.execPath, vehicle, process.argv[2]];
if (process.env.CARROT_LINUX_NODE) {
  // A Windows PC: Chrome runs here, everything else in WSL.
  const { groups: { drive, rest } } = vehicle.match(/^(?<drive>[A-Z]):(?<rest>.+)$/);
  command.splice(0, 2, 'wsl.exe', '--exec', process.env.CARROT_LINUX_NODE, '/mnt/' + drive.toLowerCase() + rest.replaceAll('\\', '/'));
}
const child = spawn(command[0], command.slice(1), { stdio: ['pipe', 'pipe', 'inherit'] });
const lines = createInterface({ input: child.stdout })[Symbol.asyncIterator]();
const first = await lines.next();
assert.match(first.value ?? '', /^http:\/\/127\.0\.0\.1:\d{5}$/);
const target = Number(new URL(first.value).port);
let turn = Promise.resolve();
const car = (...message) => turn = turn.then(async () => {
  child.stdin.write(JSON.stringify(message) + '\n');
  return JSON.parse((await lines.next()).value);
});
for (let i = 0; i < 50 && !await fetch(first.value).catch(() => null); i++) await delay(100);

const errors = [];
const results = {};
const links = [];
let browser;

async function openViewer() {
  const link = await openLink(target);
  links.push(link);
  const context = await browser.newContext({ viewport: { width: 844, height: 390 }, locale: 'ko-KR' });
  await context.addInitScript(() => {
    const seen = window.seen = { frames: [], sources: 0, sockets: 0 };
    const { requestVideoFrameCallback: request } = HTMLVideoElement.prototype;
    HTMLVideoElement.prototype.requestVideoFrameCallback = function watch(callback) {
      return request.call(this, (now, data) => {
        seen.frames.push([performance.now(), Math.round(data.mediaTime * 20), this.videoWidth]);
        callback(now, data);
      });
    };
    const create = URL.createObjectURL;
    URL.createObjectURL = value => { if (!(value instanceof Blob)) seen.sources++; return create(value); };
    const Socket = window.WebSocket;
    window.WebSocket = class extends Socket {
      constructor(url, ...rest) { super(url, ...rest); if (String(url).includes('/drive/video')) seen.sockets++; }
    };
  });
  const page = await context.newPage();
  page.setDefaultTimeout(15000);
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(link.base + '/drive');
  const says = (text, timeout) => page.locator('.drive-stage').getByText(text, { exact: true }).first().waitFor({ timeout });
  /** Milliseconds until a picture taken from now on is on screen. */
  async function fresh(timeout = 15000) {
    const started = performance.now();
    const taken = await car('frame');
    await page.waitForFunction(frame => window.seen.frames.at(-1)?.[1] >= frame, taken, { timeout, polling: 20 });
    return Math.round(performance.now() - started);
  }
  /** How old the picture is while nothing fails, at worst. */
  async function steady() {
    const times = [];
    for (let i = 0; i < 8; i++) {
      times.push(await fresh());
      await delay(130);
    }
    return Math.max(...times);
  }
  const counts = () => page.evaluate(() => [window.seen.sources, window.seen.sockets]);
  return { link, page, says, fresh, steady, counts };
}

async function start(viewer) {
  await viewer.page.locator('.drive-road__start').click();
}

/** The driver camera on the device page. It must never keep the car from driving. */
async function checkCabin() {
  const texts = labels.ko;
  const context = await browser.newContext({ viewport: { width: 390, height: 844 }, locale: 'ko-KR' });
  await context.addInitScript(() => {
    const later = window.setTimeout;
    // Three minutes pass quickly where the check asks for it.
    window.setTimeout = (run, ms, ...rest) => later(run, ms === 180000 && window.hurry ? 1500 : ms, ...rest);
  });
  const page = await context.newPage();
  page.setDefaultTimeout(15000);
  page.on('pageerror', error => errors.push(error.message));
  const stock = stockTrial();
  await page.route('**/api/v1/device/**', route => stock.respond(route, new URL(route.request().url()).pathname));
  await page.route('**/api/v1/capabilities', async route => {
    const data = await (await route.fetch()).json();
    return route.fulfill({ json: { ...data, supported_features: [...data.supported_features, 'get_stock_settings'] } });
  });
  await page.goto('http://127.0.0.1:' + target + '/system/device');
  const row = page.locator('[data-device-action="camera"] button.system-row');
  const state = value => page.locator('[data-driver-camera="' + value + '"]').waitFor();
  const requested = async value => {
    const started = performance.now();
    while (await car('driver') !== value) {
      assert.ok(performance.now() - started < 12000, 'driver camera: ' + (1 - value));
      await delay(50);
    }
    return Math.round(performance.now() - started);
  };
  assert.equal(await car('driver'), 0);
  const started = performance.now();
  await row.click();
  await state('live');
  results.cabin = Math.round(performance.now() - started);
  await requested(1);
  const video = page.locator('.driver-camera__video');
  assert.equal(await video.evaluate(el => getComputedStyle(el).transform), 'matrix(-1, 0, 0, 1, 0, 0)', 'mirrored');
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({ path: process.env.CARROT_SCREENSHOTS + '/cabin.png' });
  // The driving software still waits for the camera when the driver starts the car.
  await car('ignition');
  results['cabin ignition'] = await requested(0);
  assert.ok(results['cabin ignition'] < 1500);
  await state('onroad');
  await page.getByText(texts.cameraOnroad, { exact: true }).waitFor();
  await car('param', 'IsOnroad', '1');
  await delay(1500);
  await car('param', 'IsOnroad', '0');
  await car('ignition', false);
  await state('live');
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  results['cabin closed'] = await requested(0);
  // A page that somebody forgot ends by itself.
  await page.evaluate(() => { window.hurry = true; });
  await row.click();
  await state('live');
  await state('idle');
  await requested(0);
  await page.evaluate(() => { window.hurry = false; });
  await page.getByRole('button', { name: texts.cameraAgain, exact: true }).click();
  await state('live');
  // The phone is gone without a word.
  await context.close();
  await requested(0);
}

/** A failure of the link alone. Everything returns by itself and in time. */
async function fail(name, down, ms, up, limit) {
  const viewer = await openViewer();
  await start(viewer);
  await viewer.fresh();
  await delay(1500);
  const [sources] = await viewer.counts();
  const video = viewer.page.locator('video.drive-road__video');
  const element = await video.elementHandle();
  down(viewer.link);
  await delay(ms);
  up?.(viewer.link);
  results[name] = await viewer.fresh();
  assert.ok(results[name] < limit, `${name}: ${results[name]} ms`);
  assert.ok(await element.evaluate(video => video.isConnected));
  assert.equal((await viewer.counts())[0], sources, name + ' opened another player');
  // The picture is close to now again, not merely moving.
  await delay(1000);
  const steady = await viewer.steady();
  assert.ok(steady < 600, `${name}: ${steady} ms behind afterwards`);
  await viewer.page.context().close();
}

try {
  browser = await chromium.launch({ channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME });
  const main = await openViewer();
  const { page, says, fresh, steady, counts } = main;
  await car('param', 'CarrotVisionEnabled', '0');
  await car('param', 'IsOnroad', '0');
  // One touch. Settings and ignition may follow in any order.
  await start(main);
  await says(t.disabled);
  await car('param', 'CarrotVisionEnabled', '1');
  await says(t.offroad);
  assert.equal(await car('demand'), 0);
  await car('param', 'IsOnroad', '1');
  results.ignition = await fresh();
  await delay(1000);
  results.steady = await steady();
  assert.ok(results.steady < 500);

  const others = [
    fail('stop 0.5 s', l => { l.up = false; }, 500, l => { l.up = true; }, 1500),
    fail('stop 3 s', l => { l.up = false; }, 3000, l => { l.up = true; }, 2500),
    fail('stop 10 s', l => { l.up = false; }, 10000, l => { l.up = true; }, 5000),
    fail('300 kbps 8 s', l => { l.kbps = 300; }, 8000, l => { l.kbps = Infinity; }, 3000),
    fail('cut', l => l.cut(), 0, undefined, 1500),
  ];
  const [sources, sockets] = await counts();
  await Promise.all(others);
  assert.deepEqual(await counts(), [sources, sockets], 'other viewers disturbed this one');

  await car('loseCollector');
  await delay(300);
  results['collector lost'] = await fresh();
  assert.ok(results['collector lost'] < 2500);
  await car('restartHost', 1000);
  results['server restart'] = await fresh();
  assert.ok(results['server restart'] < 6000);
  assert.equal((await counts())[0], sources, 'the same player continues');

  // Without an encoder or a camera the figures go on alone, on the same screen.
  const canvas = page.locator('.drive-road__media canvas');
  for (const part of ['encoder', 'camera']) {
    await car(part, false);
    await delay(1000);
    const frames = await page.evaluate(() => window.seen.frames.length);
    const before = await canvas.screenshot();
    await delay(1500);
    assert.equal(await page.evaluate(() => window.seen.frames.length), frames);
    assert.ok(!before.equals(await canvas.screenshot()), 'the figures stand still without the ' + part);
    assert.equal(await page.locator('.drive-stage').getAttribute('data-phase'), 'live');
    await car(part, true);
    results[part + ' returns'] = await fresh();
  }

  // Damaged pictures cost a moment, never the player.
  await car('damage', 20);
  await delay(1000);
  results['damaged pictures'] = await fresh();

  // A hidden page needs no video and continues by itself.
  const hide = hidden => page.evaluate(hidden => {
    Object.defineProperty(document, 'hidden', { configurable: true, value: hidden });
    document.dispatchEvent(new Event('visibilitychange'));
  }, hidden);
  await hide(true);
  await delay(500);
  const shown = await page.evaluate(() => window.seen.frames.length);
  await delay(500);
  assert.equal(await page.evaluate(() => window.seen.frames.length), shown);
  await hide(false);
  results['page returns'] = await fresh();

  await car('mute', true);
  await page.locator('.drive-stage:not([data-phase=live])').waitFor();
  await car('param', 'IsOnroad', '0');
  await says(t.offroad);
  await car('mute', false);
  await car('param', 'IsOnroad', '1');
  results['next drive'] = await fresh();

  await page.locator('.drive-road__stop').click();
  await page.locator('.drive-road__start').waitFor();
  // The camera is released soon after the last viewer left.
  for (let i = 0; i < 130 && await car('demand'); i++) await delay(100);
  assert.equal(await car('demand'), 0);
  await car('param', 'IsOnroad', '0');
  await checkCabin();
  assert.deepEqual(errors, []);
  console.log('Road video passed. Milliseconds until a new picture was on screen:', JSON.stringify(results));
} catch (error) {
  console.error('so far', JSON.stringify(results), errors);
  for (const page of browser?.contexts().flatMap(context => context.pages()) ?? []) {
    console.error(await page.locator('.drive-stage').innerText().catch(() => 'closed'), await page.evaluate(() => window.seen?.frames.at(-1)));
  }
  throw error;
} finally {
  await browser?.close();
  for (const link of links) link.close();
  child.stdin.end();
  await Promise.race([once(child, 'exit'), delay(5000)]);
}
