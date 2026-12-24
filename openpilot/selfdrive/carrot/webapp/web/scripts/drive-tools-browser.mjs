import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { createRequire } from 'node:module';
import { checkAccessibility } from './accessibility.mjs';
import { cameraLabels } from '../apps/web/src/device/drive/camera-labels.ts';
import { toolsLabels } from '../apps/web/src/device/drive/tools-labels.ts';
import { preferenceLabels } from '../apps/web/src/device/preferences/labels.ts';

// 100 ms of silence, mono 16-bit PCM at 8 kHz. Exercise Chromium's actual decoder.
const wav = Buffer.concat([
  Buffer.from('UklGRmQGAABXQVZFZm10IBAAAAABAAEAQB8AAIA+AAACABAAZGF0YUAGAAA=', 'base64'),
  Buffer.alloc(1600),
]);
const clips = [
  { alert: 1, asset: 'sounds.engage.wav', once: true, engage_volume: true },
  { alert: 5, asset: 'sounds.warning_immediate.wav', once: false, engage_volume: false },
];

async function driveTrial(page, base) {
  const api = base + '/api/v1/';
  const caps = await (await page.request.get(api + 'capabilities')).json();
  caps.supported_features = ['capabilities', 'stream', 'read_preferences', 'update_preferences',
    'request_recording', 'read_camera_status', 'read_screen_recordings', 'read_sound_config', 'read_sound_asset'];
  const prefs = {
    web_language: '', web_sound_enabled: false, web_sound_volume: '1.00',
    vision_display_mode: 'normal', replay_hud_visible: false, replay_insights_tab: 'events',
  };
  const writes = [], requests = [], assets = [], subscriptions = [];
  let recordingReads = 0;
  await page.route('**/*', route => {
    const req = route.request();
    const url = req.url();
    if (url === api + 'drive/recording') {
      assert.equal(req.method(), 'PATCH');
      const body = req.postDataJSON();
      requests.push(body);
      if (requests.length === 2) return route.fulfill({ status: 409 });
      return route.fulfill({ json: { requested: body.enabled } });
    }
    if (url === api + 'web-settings' && req.method() === 'PATCH') {
      const patch = req.postDataJSON();
      writes.push(patch);
      Object.assign(prefs, patch);
      return route.fulfill({ json: prefs });
    }
    assert.equal(req.method(), 'GET');
    if (url.startsWith(api + 'logs/recordings?')) {
      assert.deepEqual(Object.fromEntries(new URL(url).searchParams), { offset: '0', limit: '1' });
      recordingReads++;
      // The first lookup races FFmpeg. The next session starts on a different file.
      const items = recordingReads === 1 ? [] : [{
        id: 'a1'.repeat(16), name: '20231114-221420.mp4', modified: 1700000040,
        active: true, ext: 'mp4', size: 65536, elapsed_ms: recordingReads === 2 ? 59250 : 0,
      }];
      return route.fulfill({ json: { revision: 'rec', total: items.length, items } });
    }
    if (url === api + 'capabilities') return route.fulfill({ json: caps });
    if (url === api + 'drive/diagnostics') {
      return route.fulfill({ json: { phase: 'idle', camera: 'waiting', signaling: false, elapsed_s: 0, events: [] } });
    }
    if (url === api + 'web-settings') return route.fulfill({ json: prefs });
    if (url === api + 'drive/sound') return route.fulfill({ json: { volume: 1, engage_volume: 1, clips } });
    const clip = clips.find(clip => url === api + 'drive/sound/' + clip.asset);
    if (clip) {
      assets.push(clip.alert);
      return route.fulfill({ contentType: 'audio/wav', headers: { 'Content-Length': String(wav.length) }, body: wav });
    }
    assert.ok(url === base + '/drive' || url.startsWith(base + '/assets/'), url);
    return route.continue();
  });

  let publish, disconnect;
  await page.routeWebSocket('**/*', socket => {
    const url = new URL(socket.url());
    assert.equal(url.origin + url.pathname, api.replace('http:', 'ws:') + 'stream');
    const topics = url.searchParams.get('topics').split(',');
    subscriptions.push(topics);
    disconnect = () => socket.close();
    const stream_epoch = 'drive-' + subscriptions.length;
    const send = frame => socket.send(JSON.stringify({ stream_epoch, ...frame }));
    send({ kind: 'hello', protocol_version: caps.protocol_version, server_build_id: caps.server_build_id,
      supported_features: topics });
    let seq = 0, drive, deviceMs = 0;
    publish = (recording, alert = 0, { age_ms = 0, warning = false, advanceMs = 1 } = {}) => {
      deviceMs += advanceMs;
      const sample = (topic, payload) => ({
        topic, payload, valid: true, stale: payload === null, age_ms: 0, ttl_ms: 15000,
        source_monotonic_time: String(deviceMs * 1e6), received_monotonic_ms: deviceMs,
      });
      const states = [sample('uiDebug', recording === null ? null : { recording })];
      if (topics.includes('selfdriveState')) {
        // A timeout refers to the last drive sample, including both timestamps.
        drive = warning
          ? { ...drive, stale: true, payload: null, age_ms, warning_until_age_ms: 15000 }
          : { ...sample('selfdriveState', { enabled: true, alert, promptSequence: 0 }), age_ms, ttl_ms: 5000 };
        states.push(drive, sample('carrotMan', { countdown: 0 }));
      }
      send(seq ? { kind: 'state', seq, states } : { kind: 'snapshot', seq, cursor: 0, jobs: null, states });
      seq++;
    };
    publish(false);
  });
  return { writes, requests, assets, subscriptions, recordingReads: () => recordingReads,
    disconnect: () => disconnect(), send: (...args) => publish(...args) };
}

const recordButton = '.drive-dock__btn--record';

async function capture(page, name) {
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'), animations: 'disabled',
  });
}

async function checkRecording(page, trial) {
  const rec = page.locator(recordButton);
  const badge = page.locator('.app-rec');
  const lang = await page.locator('html').getAttribute('lang');
  const pressed = value => page.locator(recordButton + '[aria-pressed=' + value + ']:enabled').waitFor();
  const request = async state => {
    const [response] = await Promise.all([
      page.waitForResponse('**/api/v1/drive/recording'),
      state === 'starting' ? rec.press('Enter') : rec.click(),
    ]);
    assert.equal(response.status(), state === 'refused' ? 409 : 200);
    if (response.ok()) {
      assert.equal((await response.json()).requested, state === 'starting');
      // The button itself shows the wait. Nothing covers the screen.
      await page.locator(recordButton + ':disabled .cw-spinner').waitFor();
      assert.equal(await page.locator('.device-drive__feedback').count(), 0);
    } else {
      await page.locator('.cw-toast[data-open=true]').getByText(toolsLabels[lang].stopFailed).waitFor();
      assert.ok(await rec.isEnabled());
    }
  };
  await pressed(false);
  await request('starting');
  assert.equal(await badge.count(), 0, 'a request receipt cannot turn REC on');
  assert.equal(trial.recordingReads(), 0);
  trial.send(true);
  await pressed(true);
  await badge.waitFor();
  const timer = badge.getByRole('timer', { name: toolsLabels[lang].elapsed });
  await timer.filter({ hasText: /^0:59$/ }).waitFor();
  trial.send(true, 0, { advanceMs: 750 });
  await timer.filter({ hasText: /^1:00$/ }).waitFor();
  trial.send(true, 0, { advanceMs: 3600000 });
  await timer.filter({ hasText: /^1:01:00$/ }).waitFor();
  assert.equal(trial.recordingReads(), 2, 'fresh samples must not poll the recording catalog');
  assert.ok(await page.locator('.app-topbar').evaluate(el => el.scrollWidth <= el.clientWidth + 1));
  await rec.focus();
  await checkAccessibility(page);
  await capture(page, 'recording');
  assert.ok(await page.locator('.drive-dock').evaluate(el => el.scrollWidth <= el.clientWidth + 1));
  await request('refused');
  await pressed(true);
  assert.ok(await badge.isVisible());
  await request('stopping');
  assert.ok(await badge.isVisible());
  trial.send(false);
  await pressed(false);
  await badge.waitFor({ state: 'detached' });
  assert.deepEqual(trial.requests, [{ enabled: true }, { enabled: false }, { enabled: false }]);
  trial.send(true);
  await timer.filter({ hasText: /^0:00$/ }).waitFor();
  trial.send(null);
  await badge.waitFor({ state: 'detached' });
  assert.equal(await timer.count(), 0);
  assert.equal(await rec.getAttribute('aria-pressed'), null);
  if (page.viewportSize().width === 320) {
    await request('starting');
    const timeout = page.locator('[data-recording=timeout]');
    await timeout.waitFor();
    assert.equal(await badge.count(), 0);
    await timeout.getByRole('button', { name: toolsLabels[lang].stop, exact: true }).click();
    await timeout.waitFor({ state: 'hidden' });
    assert.deepEqual(trial.requests.slice(-2), [{ enabled: true }, { enabled: false }]);
    trial.send(false);
    await pressed(false);
  }
}

async function checkSound(page, trial) {
  const lang = await page.locator('html').getAttribute('lang');
  const t = preferenceLabels[lang];
  await page.locator('.drive-fullscreen-toggle').press('Enter');
  const expanded = page.locator('.drive-workspace[data-fullscreen=true]');
  await expanded.waitFor();
  const handle = page.locator('.drive-dock-wrap[data-collapsed=true] .drive-dock-handle');
  if (await handle.isVisible()) await handle.click();
  const sound = value => page.locator('.drive-dock').getByRole('button', { name: t.sound, exact: true })
    .and(page.locator('[aria-pressed=' + value + ']'));
  assert.deepEqual(trial.assets, []);
  await sound(false).click();
  await sound(true).waitFor();
  await page.getByRole('button', { name: cameraLabels[lang].title, exact: true }).click();
  const ready = page.locator('[data-playback=ready]');
  const waiting = page.locator('[data-playback=waiting]');
  await ready.waitFor();
  await page.locator('main .cw-number-field__readout').click();
  await page.locator('.cw-number-modal__input').fill('65');
  await page.getByRole('button', { name: t.apply, exact: true }).click();
  await page.locator('main .cw-number-field__readout').filter({ hasText: '65' }).waitFor();
  await page.getByRole('button', { name: toolsLabels[lang].sample, exact: true }).click();
  await page.waitForFunction(() => window.starts.length === 1);
  await capture(page, 'sound');
  await checkAccessibility(page);
  assert.ok(await page.evaluate(() => [document.documentElement, document.querySelector('dialog[open] .cw-dialog__body')]
    .every(el => el.scrollWidth <= el.clientWidth + 1)));
  // Client expiry alone must stay silent. Only the server can confirm a timeout.
  trial.send(true, 0, { age_ms: 4500 });
  await page.locator(recordButton + '[aria-pressed=true]').waitFor({ state: 'attached' });
  await waiting.waitFor();
  assert.equal(await page.evaluate(() => window.starts.length), 1);
  assert.deepEqual(trial.assets, [1]);
  trial.send(true, 0, { warning: true, age_ms: 5001 });
  await page.waitForFunction(() => window.starts.length === 2);
  await waiting.waitFor();
  // A repeat must update the deadline without restarting. Send nothing until it ends.
  trial.send(false, 0, { warning: true, age_ms: 14000 });
  await page.locator(recordButton + '[aria-pressed=false]').waitFor({ state: 'attached' });
  await page.waitForFunction(() => window.starts[1].elapsedMs !== undefined);
  assert.equal(await page.evaluate(() => window.starts.length), 2);

  trial.send(false);
  await ready.waitFor();
  trial.send(false, 0, { warning: true, age_ms: 5001 });
  await page.waitForFunction(() => window.starts.length === 3);
  await waiting.waitFor();
  trial.send(false);
  await ready.waitFor();
  await page.waitForFunction(() => window.starts[2].elapsedMs !== undefined);
  // A socket loss stops a confirmed alarm. The new snapshot is silent.
  trial.send(false, 0, { warning: true, age_ms: 5001 });
  await page.waitForFunction(() => window.starts.length === 4);
  await waiting.waitFor();
  await trial.disconnect();
  await page.waitForFunction(() => window.starts[3].elapsedMs !== undefined);
  await ready.waitFor();
  assert.equal(await page.evaluate(() => window.starts.length), 4);
  trial.send(true, 5);
  await page.waitForFunction(() => window.starts.length === 5);
  const starts = await page.evaluate(() => window.starts);
  assert.deepEqual(starts.map(s => s.loop), [false, true, true, true, true]);
  assert.ok(starts[1].elapsedMs >= 900, 'the repeat still had one second of warning left');
  assert.ok(starts.every(s => Math.abs(s.duration - 0.1) < 0.001 && Math.abs(s.gain - 0.65) < 1e-5));
  assert.deepEqual(new Set(trial.assets), new Set([1, 5]));
  await page.locator(recordButton + '[aria-pressed=true]').waitFor({ state: 'attached' });
  await page.keyboard.press('Escape');
  await page.getByRole('dialog').waitFor({ state: 'hidden' });
  await expanded.waitFor();
  if (await handle.isVisible()) await handle.click();
  await sound(true).click();
  await sound(false).waitFor();
  await page.waitForFunction(() => window.starts[4].loopStopped);
  await page.locator(recordButton + '[aria-pressed=false]').waitFor({ state: 'attached' });
  assert.deepEqual(trial.writes, [{ web_sound_enabled: true }, { web_sound_volume: '0.65' }, { web_sound_enabled: false }]);
  await expanded.waitFor();
}

export async function checkDriveTools(parent, base) {
  if (parent.viewportSize().width !== 320 && !process.env.CARROT_SCREENSHOTS) return;
  // Socket routes and Web Audio instrumentation last only for this page.
  const page = await parent.context().newPage();
  const errors = [];
  page.on('pageerror', err => errors.push(err.message));
  page.setDefaultTimeout(8000);
  try {
    await page.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });
    await page.addInitScript(() => {
      window.starts = [];
      const sources = new WeakMap();
      const { start, stop } = AudioBufferSourceNode.prototype;
      const { createGain } = AudioContext.prototype;
      let gain;
      AudioContext.prototype.createGain = function () { return gain = createGain.call(this); };
      AudioBufferSourceNode.prototype.start = function (...args) {
        start.apply(this, args);
        const entry = { duration: this.buffer.duration, gain: gain.gain.value, loop: this.loop };
        sources.set(this, entry);
        const started = performance.now();
        this.addEventListener('ended', () => { entry.elapsedMs = performance.now() - started; });
        window.starts.push(entry);
      };
      AudioBufferSourceNode.prototype.stop = function (...args) {
        stop.apply(this, args);
        if (this.loop) sources.get(this).loopStopped = true;
      };
    });
    const trial = await driveTrial(page, base);
    await page.goto(base + '/drive');
    await checkRecording(page, trial);
    await checkSound(page, trial);
    const drive = ['carState', 'controlsState', 'uiDebug'];
    const sound = [...drive, 'selfdriveState', 'carrotMan'];
    assert.deepEqual(trial.subscriptions, [drive, sound, sound, drive]);
    assert.deepEqual(errors, []);
  } catch (error) {
    await capture(page, 'drive-tools-error');
    throw error;
  } finally {
    await page.close();
  }
}
