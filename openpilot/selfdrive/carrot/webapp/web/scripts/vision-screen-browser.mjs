// The drive screen in a real browser: the packaged page and drawing module, with a camera made here in place of
// the server. Every picture carries its own number, so each drawing tells whether its values belong to it.
//   node vision-screen-browser.mjs            CARROT_SCREENSHOTS=<dir>  CARROT_RECORDING=<dir with rlog.zst and video.mp4>
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { zstdDecompressSync } from 'node:zlib';
import { chromium } from 'playwright-core';
import { roadCopy } from '../apps/web/src/device/drive/road-copy.ts';
import { decodeLog } from '../apps/web/src/device/logs/replay/decompress.ts';
import { inspectOutput } from './outputs.mjs';
import { replayBzip2 } from './replay-fixture.mjs';

const base = 'http://carrot.test';
const recording = process.env.CARROT_RECORDING;
const t = roadCopy.ko;
const files = inspectOutput('web', 'device');
const seconds = 60;
const bits = 11;

/** Values of the drive screen, twenty a second, made from a log as the page itself does it. */
async function readValues() {
  const { instance: { exports: wasm } } = await WebAssembly.instantiate(readFileSync(new URL('../../../vision/out/carrot_replay.wasm', import.meta.url)));
  wasm.replay_open(0);
  const feed = bytes => {
    const at = wasm.abi_input(bytes.length) >>> 0; // This can move the memory.
    new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
    assert.ok(wasm.replay_feed());
  };
  if (recording) feed(zstdDecompressSync(readFileSync(join(recording, 'rlog.zst'))));
  else await decodeLog(new Blob([replayBzip2]).stream(), 'bzip2', feed);
  const count = wasm.replay_finish();
  assert.ok(count > 10);
  const ends = new Uint32Array(wasm.memory.buffer, wasm.replay_ends() >>> 0, count);
  const at = wasm.replay_values() >>> 0;
  return Array.from(ends, (end, i) => Buffer.from(wasm.memory.buffer.slice(at + (ends[i - 1] ?? 0), at + end)));
}

/** One fragment a picture. Its time is its number divided by 20, as the server does it. */
function readPictures() {
  const source = recording ? ['-i', 'pipe:0', '-vf', 'fps=20,scale=964:-2']
    : ['-f', 'lavfi', '-i', `color=s=352x220:r=20:d=${seconds}`, '-vf',
      `geq=lum='if(mod(floor(N/pow(2,floor(X*${bits}/W))),2),210,40)':cb=128:cr=128`];
  const bytes = execFileSync(process.env.CARROT_TEST_FFMPEG || 'ffmpeg', ['-v', 'error', '-nostdin', ...source, '-t', String(seconds), '-an',
    '-c:v', 'libx264', '-preset', 'veryfast', '-threads', '2', '-pix_fmt', 'yuv420p', '-bf', '0', '-g', '15', '-keyint_min', '15',
    '-sc_threshold', '0', '-f', 'mp4', '-movflags', 'frag_every_frame+empty_moov+default_base_moof', 'pipe:1'],
  { maxBuffer: 256 * 1024 * 1024, input: recording && readFileSync(join(recording, 'video.mp4')) });
  const boxes = [];
  for (let at = 0; at < bytes.length;) {
    const size = bytes.readUInt32BE(at);
    boxes.push([bytes.toString('latin1', at + 4, at + 8), bytes.subarray(at, at + size)]);
    at += size;
  }
  const first = boxes.findIndex(([name]) => name === 'moof');
  const init = Buffer.concat(boxes.slice(0, first).map(([, box]) => box));
  const codec = init.subarray(init.indexOf('avcC') + 5, init.indexOf('avcC') + 8).toString('hex');
  const pictures = [];
  for (let i = first; boxes[i]?.[0] === 'moof'; i += 2) pictures.push(Buffer.concat([boxes[i][1], boxes[i + 1][1]]));
  assert.ok(pictures.length >= seconds * 20 - 1);
  const mime = Buffer.from(`video/mp4; codecs="avc1.${codec}"`);
  return { format: Buffer.concat([Buffer.from([1, mime.length]), mime, init]), pictures };
}

const values = await readValues();
const { format, pictures } = readPictures();

/** The device's side of one page. */
function createCamera() {
  const sockets = new Set();
  const camera = { frame: 0, link: true, film: true, lag: false, connections: 0, damaged: false };
  function send(socket) {
    const { frame } = camera;
    const own = Buffer.from(values[frame % values.length]);
    if (camera.damaged) own[0] ^= 1;
    const key = frame % 15 === 0;
    const film = camera.film && !camera.lag && (socket.joined || key);
    socket.joined = film;
    const head = Buffer.alloc(10);
    head[0] = film ? 2 : 3;
    head.writeUInt32LE(frame, 1);
    head[5] = Number(key);
    head.writeUInt32LE(own.length, 6);
    socket.route.send(film ? Buffer.concat([head, own, pictures[frame]]) : Buffer.concat([head.subarray(0, 6), own]));
  }
  const begun = performance.now();
  let ticks = 0;
  let timer = setTimeout(function tick() {
    camera.frame++;
    assert.ok(camera.frame < pictures.length, 'the test took too long');
    if (camera.link) for (const socket of sockets) send(socket);
    timer = setTimeout(tick, Math.max(0, begun + ++ticks * 50 - performance.now()));
  }, 50);
  camera.connect = route => {
    camera.connections++;
    if (!camera.link) return;
    const socket = { route, joined: false };
    sockets.add(socket);
    route.onClose(() => sockets.delete(socket));
    route.onMessage(() => {});
    route.send(JSON.stringify({ status: 'live' }));
    route.send(format);
  };
  camera.viewers = () => sockets.size;
  camera.cut = () => { for (const { route } of sockets) route.close({ code: 1011 }); sockets.clear(); };
  camera.stop = () => clearTimeout(timer);
  return camera;
}

/** Notes what the drawing module is told, and the number written in the picture at that very moment. */
function watchPage([bits, blind]) {
  const seen = window.seen = { draws: [], sources: 0, gl: [] };
  if (blind) window.MediaSource = window.ManagedMediaSource = undefined;
  const eye = new OffscreenCanvas(bits, 1).getContext('2d', { willReadFrequently: true });
  const { instantiate } = WebAssembly;
  WebAssembly.instantiate = async (module, imports) => {
    const instance = await instantiate(module, imports);
    const { exports } = instance;
    if (!exports.screen_draw) return instance;
    let frame;
    return { exports: { ...exports,
      screen_step(seconds, video, wide) { frame = Math.round(seconds * 20); return exports.screen_step(seconds, video, wide); },
      screen_draw(texture) {
        let picture;
        const video = document.querySelector('.drive-road__video');
        if (texture && video) {
          eye.drawImage(video, 0, 0, bits, 1);
          const { data } = eye.getImageData(0, 0, bits, 1);
          picture = 0;
          for (let bit = 0; bit < bits; bit++) picture += data[bit * 4] > 125 ? 2 ** bit : 0;
        }
        seen.draws.push({ at: performance.now(), frame, picture });
        return exports.screen_draw(texture);
      } } };
  };
  const create = URL.createObjectURL;
  URL.createObjectURL = value => { if (!(value instanceof Blob)) seen.sources++; return create(value); };
  const { getContext } = HTMLCanvasElement.prototype;
  HTMLCanvasElement.prototype.getContext = function (kind, ...rest) {
    const context = getContext.call(this, kind, ...rest);
    if (kind === 'webgl2' && !seen.gl.includes(context)) seen.gl.push(context);
    return context;
  };
}

const browser = await chromium.launch({ channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME,
  args: process.platform === 'win32' ? [] : ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const errors = [];
const results = {};
const cameras = [];

async function open(width, height, { theme = 'dark', blind = false, scale = 2 } = {}) {
  const context = await browser.newContext({ viewport: { width, height }, deviceScaleFactor: scale, locale: 'ko-KR', colorScheme: theme });
  await context.addInitScript(watchPage, [bits, blind]);
  const camera = createCamera();
  cameras.push(camera);
  const prefs = { web_language: '', web_sound_enabled: false, web_sound_volume: '1.00',
    vision_display_mode: 'normal', replay_hud_visible: true, replay_insights_tab: 'events' };
  await context.route('**/*', route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === '/api/v1/capabilities') return route.fulfill({ json: { protocol_version: 1, server_build_id: 'test', supported_features: ['capabilities', 'road_video', 'read_preferences', 'update_preferences'] } });
    if (pathname === '/api/v1/web-settings') {
      Object.assign(prefs, route.request().postDataJSON());
      return route.fulfill({ json: prefs });
    }
    if (pathname.startsWith('/api/')) return route.fulfill({ status: 404 });
    const path = files.get(pathname.slice(1)) ?? files.get('index.html');
    return route.fulfill({ path, contentType: path.endsWith('.wasm') ? 'application/wasm' : undefined });
  });
  await context.routeWebSocket('**/api/**', route => { if (route.url().endsWith('/drive/video')) camera.connect(route); });
  const page = await context.newPage();
  page.setDefaultTimeout(15000);
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(base + '/drive');
  const canvas = page.locator('.drive-road__media canvas');
  const view = {
    page, camera, canvas,
    start: () => page.locator('.drive-road__start').click(),
    says: text => page.locator('.drive-stage').getByText(text, { exact: true }).waitFor(),
    draws: () => page.evaluate(() => window.seen.draws),
    counts: () => page.evaluate(() => [window.seen.sources, window.seen.gl.length]),
    /** Milliseconds until values taken from now on are drawn, over their picture or without one. */
    async fresh(film = true) {
      const started = performance.now();
      const taken = camera.frame;
      await page.waitForFunction(([taken, film]) => {
        const last = window.seen.draws.at(-1);
        return last?.frame >= taken && (last.picture !== undefined) === film;
      }, [taken, film], { polling: 20 });
      return Math.round(performance.now() - started);
    },
    async paired(since = 0) {
      // While the module draws its very first pictures (shaders, glyphs), the video runs on below it for a moment.
      const all = await view.draws();
      const draws = all.slice(since).filter(draw => draw.picture !== undefined && draw.at > all[0].at + 1000);
      assert.ok(draws.length > 10, 'too few pictures: ' + draws.length);
      if (recording) return;
      // A busy browser can show the next picture while this one is being drawn. The drawing right after it has to match again.
      const late = draws.filter((draw, i) => draw.picture === draw.frame + 1
        && (i === draws.length - 1 || draws[i + 1].frame === draw.picture && draws[i + 1].picture === draw.picture));
      assert.ok(late.length <= draws.length / 10, late.length + ' of ' + draws.length + ' pictures were ahead of their values');
      const wrong = draws.filter(draw => draw.picture !== draw.frame && !late.includes(draw));
      assert.deepEqual(wrong, [], wrong.length + ' of ' + draws.length + ' pictures got the values of another one');
    },
    /** The box of the drive screen in its pane, and how sharp it is. */
    async box() {
      const pane = await page.locator('.drive-road__media').boundingBox();
      const box = await canvas.boundingBox();
      assert.ok(Math.abs(box.x + box.width / 2 - pane.x - pane.width / 2) < 1.5 && Math.abs(box.y + box.height / 2 - pane.y - pane.height / 2) < 1.5, 'centred');
      return { pane, right: box.x + box.width, top: box.y, width: box.width, height: box.height,
        ratio: Math.round(await canvas.evaluate(el => el.width / el.clientWidth) * 100) / 100 };
    },
    async modes(name) {
      const wanted = {
        normal: ({ width, height }) => Math.min(width, height * 2),
        crop: ({ width }) => width,
        fit: ({ width, height }) => Math.min(width, height * 2) * 0.94,
      };
      for (const [mode, width] of Object.entries(wanted)) {
        await page.locator('.drive-road__media[data-display=' + mode + ']').waitFor();
        await view.fresh();
        const box = await view.box();
        assert.ok(Math.abs(box.width - width(box.pane)) < 0.1, mode + ': ' + JSON.stringify(box));
        assert.match(await page.locator('.drive-stage').evaluate(el => getComputedStyle(el).backgroundColor), /^lab\(0\./, 'black around the picture');
        assert.ok(Math.abs(box.height - (mode === 'crop' ? box.pane.height : box.width / 2)) < 2, mode + ': ' + JSON.stringify(box));
        assert.ok(box.ratio >= Math.min(scale, 2160 / Math.max(box.width, box.height)) - 0.02, 'blurred: ' + JSON.stringify(box));
        const buttons = await page.locator('.drive-road__controls').boundingBox();
        assert.ok(mode === 'crop' || buttons.y + buttons.height <= box.top || buttons.y >= box.top + 0.155 * box.height
          || buttons.x >= box.right - 0.03 * box.width,
          mode + ': the buttons cover the badge in the corner ' + JSON.stringify({ buttons, box }));
        await view.shot(name + '-' + mode);
        await page.locator('.drive-road__display').click();
      }
    },
    async shot(name) {
      if (process.env.CARROT_SCREENSHOTS) await page.screenshot({ path: join(process.env.CARROT_SCREENSHOTS, 'vision-' + name + '.png') });
    },
    close: async () => { camera.stop(); await context.close(); },
  };
  return view;
}

try {
  const view = await open(390, 844, { theme: 'light' });
  const { page, camera, says, fresh, counts, paired } = view;
  await view.start();
  results.start = await fresh();
  await delay(2500);
  results.steady = await fresh();
  assert.ok(results.steady < 600);
  await paired();
  await view.modes('portrait');
  // Turning the phone keeps the player and the canvas.
  await page.setViewportSize({ width: 844, height: 390 });
  await view.modes('landscape');
  const [sources, contexts] = await counts();
  assert.deepEqual([sources, contexts], [1, 1]);

  // The link falls silent for a moment. The last picture stays, then the page says what happens.
  camera.link = false;
  await delay(800);
  assert.equal(await page.locator('.drive-stage').getAttribute('data-phase'), 'live');
  await says(t.retrying);
  camera.link = true;
  results.silence = await fresh();
  let since = (await view.draws()).length;
  const { connections } = camera;
  camera.cut();
  const cut = performance.now();
  while (camera.connections === connections) await delay(10);
  await fresh();
  results.cut = Math.round(performance.now() - cut);
  assert.ok(results.cut < 1500);
  await delay(1000);
  await paired(since);

  // A slow link gets only the newest values between the pictures it can take.
  camera.lag = true;
  await delay(700);
  camera.lag = false;
  results.lag = await fresh();
  assert.equal((await counts())[0], sources, 'the same player continues');

  // Without a camera or encoder the values go on alone, and the pictures return in step.
  camera.film = false;
  results['values only'] = await fresh(false);
  assert.equal(await page.locator('.drive-stage').getAttribute('data-phase'), 'live');
  await view.shot('values');
  camera.film = true;
  results['pictures return'] = await fresh();
  since = (await view.draws()).length;
  await delay(1000);
  await paired(since);

  // Lost graphics come back on a new canvas.
  await page.evaluate(() => window.seen.gl.at(-1).getExtension('WEBGL_lose_context').loseContext());
  await page.waitForFunction(count => window.seen.gl.length > count, contexts);
  results['graphics lost'] = await fresh();
  assert.equal(await view.canvas.count(), 1);

  // A hidden page holds no connection.
  const hide = hidden => page.evaluate(hidden => {
    Object.defineProperty(document, 'hidden', { configurable: true, value: hidden });
    document.dispatchEvent(new Event('visibilitychange'));
  }, hidden);
  await hide(true);
  await delay(200);
  assert.equal(camera.viewers(), 0);
  since = (await view.draws()).length;
  await delay(500);
  assert.equal((await view.draws()).length, since);
  await hide(false);
  results['page returns'] = await fresh();

  // Values of another software version. The page has to be loaded again.
  camera.damaged = true;
  await says(t.outdated);
  camera.damaged = false;
  await fresh();
  await page.locator('.drive-road__stop').click();
  await page.locator('.drive-road__start').waitFor();
  await delay(200);
  assert.deepEqual([camera.viewers(), await view.canvas.count()], [0, 0]);
  await view.close();

  const blind = await open(1280, 800, { theme: 'light', blind: true, scale: 1 });
  await blind.start();
  results['no video support'] = await blind.fresh(false);
  await blind.box();
  await blind.close();
  for (const [name, width, height, theme] of [['desktop', 1280, 800, 'dark'], ['desktop-light', 1280, 800, 'light']]) {
    if (!process.env.CARROT_SCREENSHOTS) break;
    const look = await open(width, height, { theme });
    await look.start();
    await look.fresh();
    await delay(3000);
    await look.shot(name);
    await look.close();
  }
  assert.deepEqual(errors, []);
  console.log('Drive screen passed. Milliseconds until new values were drawn:', JSON.stringify(results));
} catch (error) {
  for (const page of browser.contexts().flatMap(context => context.pages())) {
    await page.screenshot({ path: join(process.env.CARROT_SCREENSHOTS ?? tmpdir(), 'vision-failed.png') }).catch(() => {});
    console.error(await page.evaluate(() => window.seen?.draws.slice(-3)).catch(() => 'closed'));
  }
  console.error('so far', JSON.stringify(results), errors);
  throw error;
} finally {
  for (const camera of cameras) camera.stop();
  await browser.close();
}
