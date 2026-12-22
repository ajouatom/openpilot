import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { createRequire } from 'node:module';
import { checkAccessibility } from './accessibility.mjs';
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
    'request_recording', 'read_sound_config', 'read_sound_asset'];
  const prefs = {
    web_language: '', web_sound_enabled: false, web_sound_volume: '1.00',
    vision_display_mode: 'normal', replay_hud_visible: false, replay_insights_tab: 'events',
  };
  const writes = [], requests = [], assets = [], subscriptions = [];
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
    if (url === api + 'capabilities') return route.fulfill({ json: caps });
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

  let publish;
  await page.routeWebSocket('**/*', socket => {
    const url = new URL(socket.url());
    assert.equal(url.origin + url.pathname, api.replace('http:', 'ws:') + 'stream');
    const topics = url.searchParams.get('topics').split(',');
    subscriptions.push(topics);
    const stream_epoch = 'drive-' + subscriptions.length;
    const send = frame => socket.send(JSON.stringify({ stream_epoch, ...frame }));
    send({ kind: 'hello', protocol_version: caps.protocol_version, server_build_id: caps.server_build_id,
      supported_features: topics });
    let seq = 0;
    publish = (recording, alert = 0) => {
      const sample = (topic, payload) => ({
        topic, payload, valid: true, stale: payload === null, age_ms: 0, ttl_ms: 15000,
        source_monotonic_time: String((seq + 1) * 1e6), received_monotonic_ms: seq + 1,
      });
      const states = [sample('uiDebug', recording === null ? null : { recording })];
      if (topics.includes('selfdriveState')) states.push(
        sample('selfdriveState', { enabled: true, alert, promptSequence: 0 }),
        sample('carrotMan', { countdown: 0 }),
      );
      send(seq ? { kind: 'state', seq, states } : { kind: 'snapshot', seq, cursor: 0, jobs: null, states });
      seq++;
    };
    publish(false);
  });
  return { writes, requests, assets, subscriptions, send: (...args) => publish(...args) };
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
  const pressed = value => page.locator(recordButton + '[aria-pressed=' + value + ']:enabled').waitFor();
  const request = async state => {
    const [response] = await Promise.all([
      page.waitForResponse('**/api/v1/drive/recording'),
      state === 'starting' ? rec.press('Enter') : rec.click(),
    ]);
    assert.equal(response.status(), state === 'refused' ? 409 : 200);
    if (response.ok()) assert.equal((await response.json()).requested, state === 'starting');
    await page.locator('[data-recording=' + state + ']').waitFor();
    assert.equal(await rec.isDisabled(), state !== 'refused');
  };
  await pressed(false);
  await request('starting');
  assert.equal(await badge.count(), 0, 'a request receipt cannot turn REC on');
  trial.send(true);
  await pressed(true);
  await badge.waitFor();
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
  await badge.waitFor();
  trial.send(null);
  await badge.waitFor({ state: 'detached' });
  assert.equal(await rec.getAttribute('aria-pressed'), null);
  if (page.viewportSize().width === 320) {
    await request('starting');
    const timeout = page.locator('[data-recording=timeout]');
    await timeout.waitFor();
    assert.equal(await badge.count(), 0);
    const lang = await page.locator('html').getAttribute('lang');
    await timeout.getByRole('button', { name: toolsLabels[lang].stop, exact: true }).click();
    await page.locator('[data-recording=stopping]').waitFor();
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
  await page.locator('.drive-dock').getByRole('button', { name: t.sound, exact: true }).click();
  const toggle = page.getByRole('switch', { name: t.sound, exact: true });
  await page.locator('[data-playback=off]').waitFor();
  assert.deepEqual(trial.assets, []);
  await toggle.click();
  await page.locator('[data-playback=ready]').waitFor();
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
  trial.send(true, 5);
  await page.waitForFunction(() => window.starts.length === 2);
  const starts = await page.evaluate(() => window.starts);
  assert.deepEqual(starts.map(s => s.loop), [false, true]);
  assert.ok(starts.every(s => Math.abs(s.duration - 0.1) < 0.001 && Math.abs(s.gain - 0.65) < 1e-5));
  assert.deepEqual(new Set(trial.assets), new Set([1, 5]));
  await page.locator(recordButton + '[aria-pressed=true]').waitFor({ state: 'attached' });
  await toggle.click();
  await page.locator('[data-playback=off]').waitFor();
  await page.waitForFunction(() => window.loopStopped);
  await page.locator(recordButton + '[aria-pressed=false]').waitFor({ state: 'attached' });
  assert.deepEqual(trial.writes, [{ web_sound_enabled: true }, { web_sound_volume: '0.65' }, { web_sound_enabled: false }]);
  await page.keyboard.press('Escape');
  await page.getByRole('dialog').waitFor({ state: 'hidden' });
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
      const { start, stop } = AudioBufferSourceNode.prototype;
      const { createGain } = AudioContext.prototype;
      let gain;
      AudioContext.prototype.createGain = function () { return gain = createGain.call(this); };
      AudioBufferSourceNode.prototype.start = function (...args) {
        start.apply(this, args);
        window.starts.push({ duration: this.buffer.duration, gain: gain.gain.value, loop: this.loop });
      };
      AudioBufferSourceNode.prototype.stop = function (...args) {
        stop.apply(this, args);
        if (this.loop) window.loopStopped = true;
      };
    });
    const trial = await driveTrial(page, base);
    await page.goto(base + '/drive');
    await checkRecording(page, trial);
    await checkSound(page, trial);
    const drive = ['carState', 'controlsState', 'uiDebug'];
    assert.deepEqual(trial.subscriptions, [drive, [...drive, 'selfdriveState', 'carrotMan'], drive]);
    assert.deepEqual(errors, []);
  } catch (error) {
    await capture(page, 'drive-tools-error');
    throw error;
  } finally {
    await page.close();
  }
}
