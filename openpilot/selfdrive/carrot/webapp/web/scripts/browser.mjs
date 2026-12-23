import { checkAccessibility as inspectPage } from './accessibility.mjs';
// Serve packaged device pages and the catalog directly from Rust. The harness
// supplies demo files, failure responses and synthetic device settings.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { createRequire } from 'node:module';
import { createInterface } from 'node:readline';
import { basename, join, resolve } from 'node:path';
import { copyFileSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { stageStatic } from '../../deploy/static.mjs';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { deviceApps, inspectOutput } from './outputs.mjs';
import { checkNavigation } from './navigation-browser.mjs';
import { settingsTrial, checkSettingEditors } from './settings-browser.mjs';
import { checkSettingRows } from './settings-rows-browser.mjs';
import { profileTrial, checkProfiles } from './profiles-browser.mjs';
import { popularTrial, checkPopular } from './popular-browser.mjs';
import { stockTrial, checkStock } from './stock-browser.mjs';
import { vehicleTrial, checkVehicle } from './vehicle-browser.mjs';
import { systemTrial, checkSystem, checkUnsupportedSystem } from './system-browser.mjs';
import { updateTrial, checkUpdate, checkUnsupportedUpdate } from './update-browser.mjs';
import { checkNotifications } from './notification-browser.mjs';
import { checkPreferences } from './preferences-browser.mjs';
import { checkVision } from './vision-browser.mjs';
import { checkModels } from './models-browser.mjs';
import { checkBackup } from './backup-browser.mjs';
import { checkDestination } from './destination-browser.mjs';
import { checkPower } from './power-browser.mjs';
import { checkAssistant } from './assistant-browser.mjs';
import { checkDiagnostics } from './diagnostics-browser.mjs';
import { checkRecovery } from './recovery-browser.mjs';
import { checkTerminal } from './terminal-browser.mjs';
import { checkSshKeys } from './ssh-keys-browser.mjs';
import { checkObd } from './obd-browser.mjs';
import { checkBluetooth } from './bluetooth-browser.mjs';
import { checkDashcam } from './dashcam-browser.mjs';
import { checkCamera } from './camera-browser.mjs';
import { checkDriveTools } from './drive-tools-browser.mjs';
import { checkDrive } from './drive-browser.mjs';
import { checkIntro } from './intro-browser.mjs';
import { copy as settingsCopy } from '../apps/web/src/device/settings/labels.ts';
import { reduceStream } from '../packages/protocol/src/stream.ts';

const win = process.platform === 'win32';
const binary = fileURLToPath(new URL(win ? '../../target/x86_64-pc-windows-gnu/release/carrot-web.exe' : '../../target/release/carrot-web', import.meta.url));
const axe = createRequire(import.meta.url).resolve('axe-core/axe.min.js');
const dir = mkdtempSync(join(tmpdir(), 'carrot-web-'));
process.on('exit', () => rmSync(dir, { recursive: true, force: true, maxRetries: 3 }));
const executable = join(dir, basename(binary));
copyFileSync(binary, executable);
const packaged = stageStatic(dir);
const server = spawn(executable, [], { stdio: ['ignore', 'pipe', 'inherit'] });
const lines = createInterface({ input: server.stdout });
let browser;
try {
  const [line] = await once(lines, 'line', { signal: AbortSignal.timeout(5000) });
  assert.match(line, /^listening http:\/\/127\.0\.0\.1:\d+$/);
  const base = line.slice('listening '.length);
  for (const file of packaged) {
    const url = base + file.slice('static'.length);
    const response = await fetch(url);
    if (file.startsWith('static/support/')) {
      assert.equal(response.status, 404, file);
      assert.equal((await response.json()).code, 'NOT_FOUND');
      continue;
    }
    assert.equal(response.status, 200, file);
    const etag = response.headers.get('etag');
    assert.ok(etag);
    assert.equal(response.headers.get('cache-control'), url.includes('/assets/') ? 'public, max-age=31536000, immutable' : 'no-cache');
    assert.equal((await fetch(url, { headers: { 'If-None-Match': etag } })).status, 304);
    await response.body.cancel();
  }
  const missing = await fetch(base + '/api/v1/unknown');
  assert.equal(missing.status, 404);
  assert.equal((await missing.json()).code, 'NOT_FOUND');
  await checkRecovery(base);
  const files = new Map();
  for (const app of [...deviceApps, 'gallery']) {
    const prefix = '/' + app + '/dist/';
    for (const [name, path] of inspectOutput(app, 'demo')) {
      files.set(prefix + name, path);
      if (name === 'index.html') files.set(prefix, path);
    }
  }
  browser = await chromium.launch({ channel: 'chrome', headless: true });
  const errors = [];
  for (const [width, height, theme, locale] of [
    [320, 680, 'light', 'ko-KR'], [844, 390, 'dark', 'zh-CN'], [1280, 800, 'dark', 'en-US'],
  ]) {
    const context = await browser.newContext({ viewport: { width, height }, colorScheme: theme, locale, hasTouch: width === 320 });
    const page = await context.newPage();
    page.setDefaultTimeout(8000);
    page.on('pageerror', error => errors.push(error.name));
    let state = 'real';
    await checkTerminal(page, base, theme, locale);
    let checks = 0;
    let snapshots = 0;
    const brightness = { name: 'ShowCustomBrightness', value: 37, writes: 0, response: 'ok' };
    const settings = settingsTrial(brightness);
    let stale = width === 320;
    const profiles = profileTrial(brightness);
    const popular = popularTrial(brightness);
    const stock = stockTrial();
    const vehicle = vehicleTrial();
    const system = systemTrial();
    const update = updateTrial();
    let favorites = [];
    const audit = {
      count: 1, fingerprint: '17b03108', revision: 'initial', comparison: 'missing',
      baseline_ts: null, baseline_code: null, can_save: true, history_available: true, differences: [], history: [],
    };
    await page.route('**/*', async route => {
      const request = route.request();
      const { origin, pathname } = new URL(request.url());
      if (state === 'trial' && origin === base) {
        if (pathname === '/api/v1/system/status') return system.respond(route);
        if (pathname.startsWith('/api/v1/system/update') ||
          (request.method() !== 'GET' && /^\/system\/update(?:\/|$)/.test(new URL(request.frame().url()).pathname))) {
          return update.respond(route, pathname);
        }
        if (pathname === '/api/v1/device/vehicle') return vehicle.respond(route, pathname);
        if (pathname.startsWith('/api/v1/device/')) return stock.respond(route, pathname);
        if (pathname.startsWith('/api/v1/settings/popular')) return popular.respond(route, pathname);
        if (pathname.startsWith('/api/v1/settings/profiles')) return profiles.respond(route, pathname);
        if (pathname === '/api/v1/settings/value' || pathname === '/api/v1/settings/unit') return settings.respond(route, pathname);
        if (pathname === '/api/v1/settings/audit' && request.method() === 'GET') return route.fulfill({ json: audit });
        if (pathname === '/api/v1/settings/baseline' && request.method() === 'POST') {
          assert.deepEqual(request.postDataJSON(), { expected_revision: audit.revision });
          if (stale) {
            stale = false;
            audit.revision = 'newer';
            return route.fulfill({ status: 409 });
          }
          Object.assign(audit, { baseline_code: audit.fingerprint, baseline_ts: 1700000000, can_save: false, comparison: 'same' });
          return route.fulfill({ json: audit });
        }
        if (pathname === '/api/v1/settings/favorites' && request.method() === 'PATCH') {
          const { name, favorite } = request.postDataJSON();
          assert.ok(Object.hasOwn(settings.versions, name));
          assert.deepEqual(request.postDataJSON(), { name, favorite: !favorites.includes(name) });
          favorites = favorite ? [...favorites, name] : favorites.filter(id => id !== name);
          return route.fulfill({ json: { favorites } });
        }
      }
      if (origin === base && request.method() === 'GET') {
        if (files.has(pathname)) return route.fulfill({ path: files.get(pathname) });
        if (pathname === '/api/v1/capabilities' && !request.frame().url().includes('/dist/')) {
          checks++;
          assert.ok(!(await request.headerValue('authorization')) && !(await request.headerValue('cookie')));
          if (state === 'offline') return route.fulfill({ status: 503 });
          if (state === 'incompatible') return route.fulfill({ json: { protocol_version: -1 } });
          if (state === 'trial') {
            const data = await (await route.fetch()).json();
            data.supported_features.push(...settings.features, 'settings_audit', 'save_settings_baseline', 'set_setting_favorite',
              ...profiles.features, ...popular.features, ...stock.features, ...vehicle.features, ...system.features, ...update.features);
            return route.fulfill({ json: data });
          }
          if (state === 'unsupported') {
            const data = await (await route.fetch()).json();
            return route.fulfill({ json: { ...data, supported_features: ['capabilities'] } });
          }
          return route.continue();
        }
        if (pathname === '/api/v1/settings/snapshot' && !request.frame().url().includes('/dist/')) {
          snapshots++;
          if (state === 'missing') return route.fulfill({ status: 503 });
          if (state === 'trial') {
            const data = await (await route.fetch()).json();
            Object.assign(data.values, profiles.current(), settings.values);
            data.favorites = favorites;
            data.can_customize = true;
            data.versions = settings.versions;
            data.unit_indices = settings.units;
            data.unit_cycle = [1, 2, 5, 10, 50, 100];
            data.is_metric = false;
            return route.fulfill({ json: data });
          }
          if (state !== 'imperial') return route.continue();
          const response = await route.fetch();
          const data = await response.json();
          return route.fulfill({ json: { ...data, is_metric: false, values: { AutoTurnControlSpeedTurn: 80 } } });
        }
        if (pathname === '/api/v1/jobs' || pathname.startsWith('/assets/') || request.isNavigationRequest()) return route.continue();
      }
      errors.push(origin === base ? 'Unexpected local request ' + pathname : 'External request');
      return route.abort();
    });
    async function checkPage(selector) {
      await page.locator(selector).first().waitFor();
      await page.evaluate(() => document.fonts.ready);
      assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, selector);
    }
    const checkAccessibility = () => inspectPage(page);
    await page.goto(base + '/gallery/dist/');
    await checkPage('[data-live-demo="button"]');
    await page.locator('[data-theme-toggle]').click();
    await page.locator('a[href*="/web/dist/"]').first().click();
    await checkPage('.settings-page');
    for (const [path, selector] of [['drive', '.drive-page'], ['logs', '.logs-page'], ['system', '.system-page'], ['terminal', '#terminal-input'], ['settings', '.settings-page']]) {
      await page.locator('nav a[href="#/' + path + '"]:visible').first().click();
      await checkPage(selector);
    }
    if (locale === 'ko-KR') {
      // Round-trip synthetic settings up to the preview, without applying them.
      await page.goto(base + '/web/dist/#/system/backup');
      await page.locator('[data-backup="qr-backup"] button').click();
      const image = await page.locator('dialog[open] .system-backup__qr').getAttribute('src');
      assert.ok(image.startsWith('data:image/png;base64,'));
      await page.keyboard.press('Escape');
      await page.locator('[data-backup="qr-restore"] button').click();
      await page.locator('dialog[open] input[type=file]').setInputFiles({
        name: 'preview.png', mimeType: 'image/png', buffer: Buffer.from(image.split(',')[1], 'base64'),
      });
      await page.locator('dialog[open] strong[role=status]').waitFor();
      await page.keyboard.press('Escape');
    }
    await page.goto(base + '/intro/dist/#/intro?preview=1');
    await checkPage('.intro-lang-grid');
    assert.equal(checks, 0);
    await page.addInitScript({ path: axe });
    const retry = page.locator('.device-connection button:enabled');
    for (const app of deviceApps) {
      state = 'offline';
      const entry = await page.goto(base + (app === 'web' ? '/system/update' : '/intro/restore'));
      assert.match(entry.headers()['content-security-policy'], /script-src 'self'/);
      await checkPage('.device-connection button:enabled');
      const status = page.locator('.device-connection [role=status]');
      const messages = new Set([await status.textContent()]);
      for (state of ['incompatible', 'real']) {
        await retry.click();
        if (app === 'web' && state === 'real') {
          messages.add(await checkUnsupportedUpdate(page));
          continue;
        }
        await retry.waitFor();
        messages.add(await status.textContent());
        assert.equal(await page.locator('.device-connection').getAttribute('data-state'), state === 'real' ? 'connected' : state);
      }
      assert.equal(messages.size, 3);
      assert.equal(await page.locator('html').getAttribute('data-theme'), theme);
      assert.equal(await page.locator('html').getAttribute('lang'), locale === 'zh-CN' ? 'zh-Hans' : locale.split('-')[0]);
      await checkAccessibility();
      if (process.env.CARROT_SCREENSHOTS) {
        await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, app + '-' + width + '.png') });
      }
    }
    assert.equal(checks, deviceApps.length * 3);
    // Exercise a genuine browser upgrade under the packaged page's CSP.
    const frames = await page.evaluate(() => new Promise((resolve, reject) => {
      const socket = new WebSocket('/api/v1/stream');
      const messages = [];
      const timer = setTimeout(() => socket.close(), 5000);
      socket.onclose = () => reject(new Error('Stream closed before the initial snapshot'));
      socket.onmessage = ({ data }) => {
        messages.push(JSON.parse(data));
        if (messages.length === 2) {
          clearTimeout(timer);
          resolve(messages);
          socket.close();
        }
      };
    }));
    const initial = frames.reduce((state, frame) => reduceStream(state, frame, performance.now()), null);
    assert.equal(initial?.seq, 0);
    assert.deepEqual(initial.states, {});
    assert.deepEqual(initial.jobs, { jobs: [] });
    await page.locator('a[href="/"]').click();
    await page.waitForURL(base + '/system');
    await checkPage('main a[href="/system/update"]');
    assert.equal(await page.locator('main section').count(), 3);
    assert.equal(await page.locator('main section:last-of-type a[href="/system/device"]').count(), 1);
    await checkUnsupportedSystem(page);
    await checkAccessibility();
    if (process.env.CARROT_SCREENSHOTS) {
      await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'system-unsupported-' + width + '.png') });
    }
    await page.locator('main a[href="/system/update"]').click();
    await page.locator('.cw-page-back[href="/system"]').click();
    await page.waitForURL(base + '/system');
    assert.equal(snapshots, 0);
    await page.evaluate(() => {
      localStorage.setItem('cw-web-IsMetric', '1');
      localStorage.setItem('cw-web-settings-v1', JSON.stringify({ AutoTurnControlSpeedTurn: 10 }));
    });
    for (const path of ['drive', 'logs', 'terminal', 'settings', 'system']) {
      const link = page.locator('nav a[href="/' + path + '"]:visible');
      if (width === 320) await link.tap();
      else await link.click();
      await page.waitForURL(base + '/' + path);
      await checkPage('nav a[aria-current="page"][href="/' + path + '"]:visible');
      if (path === 'settings') {
        await checkPage('main a[href$="group=ATC_GENERAL"]');
        if (process.env.CARROT_SCREENSHOTS) {
          await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'settings-' + width + '.png'), animations: 'disabled' });
        }
        await page.locator('main a[href$="group=ATC_GENERAL"]').click();
        await page.locator('main a[href$="item=AutoTurnControl"]').click();
        await page.locator('main a[href$="item=AutoTurnControlRightLaneChange"]').click();
        await checkPage('main .cw-page-back[href$="item=AutoTurnControl"]');
        await page.goBack();
        await page.goBack();
        await page.locator('main a[href$="item=AutoTurnControlSpeedTurn"]').click();
        await checkPage('main dd');
        assert.doesNotMatch(await page.locator('main dd').first().innerText(), /\d/);
        const facts = page.locator('main .setting-dialog__kv dd');
        assert.equal(await facts.count(), 3);
        assert.match(await facts.last().innerText(), / – /);
        if (process.env.CARROT_SCREENSHOTS) {
          await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'value-' + width + '.png') });
        }
        assert.equal(snapshots, 1);
        await checkAccessibility();
      }
    }
    const openSearch = page.locator('.app-search');
    const dialog = page.locator('dialog[open]');
    await openSearch.click();
    await dialog.locator('input:focus').waitFor();
    assert.equal(await dialog.locator('a').count(), 0);
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    await page.locator('.app-search:focus').waitFor();
    assert.equal(page.url(), base + '/system');
    await page.keyboard.press('Control+k');
    await dialog.locator('input').fill('eGPU');
    await page.keyboard.press('ArrowDown');
    await dialog.locator('a[href="/system/models"]:focus').waitFor();
    await page.keyboard.press('Enter');
    await page.waitForURL(base + '/system/models');
    await page.locator('main:focus').waitFor();
    await page.goBack();
    await page.waitForURL(base + '/system');
    await openSearch.click();
    await dialog.locator('input').fill('NNFF');
    await dialog.locator('a[href$="item=NNFF"]').click();
    await checkPage('main dd');
    assert.match(page.url(), /item=NNFF$/);
    await page.goBack();
    await page.waitForURL(base + '/system');
    state = 'unsupported';
    const before = snapshots;
    const detail = base + '/settings/ATC?group=ATC_GENERAL&item=AutoTurnControlSpeedTurn';
    await page.goto(detail);
    const retrySettings = page.locator('.device-connection[data-state="connected"] button:enabled');
    await retrySettings.waitFor();
    assert.equal(snapshots, before);
    state = 'missing';
    await retrySettings.click();
    await retrySettings.waitFor();
    assert.equal(snapshots, before + 1);
    state = 'imperial';
    await retrySettings.click();
    await checkPage('main dd');
    assert.equal(await page.locator('main dd').first().innerText(), '49.71 mph');
    assert.equal(await page.locator('main .cw-number-field').count(), 0);
    state = 'trial';
    await page.goto(base + '/settings/DISPLAY?group=DISP_BRIGHT&item=' + brightness.name);
    const save = page.locator('main [role=group] > .cw-btn--primary');
    const increment = page.locator('main .cw-number-field__btn').last();
    const current = page.locator('main dd').first();
    const labels = settingsCopy[await page.locator('html').getAttribute('lang')];
    const saved = async (value, outcome = 'saved') => {
      await current.filter({ hasText: value + '%' }).waitFor();
      await page.locator('main .app-prefs-group [role=status]').filter({ hasText: labels[outcome] }).waitFor();
      assert.ok(await save.isDisabled());
    };
    await checkPage('main .cw-number-field');
    await checkPopular(page, popular, save, checkAccessibility);
    assert.ok(await save.isDisabled());
    await increment.click();
    assert.equal(await current.innerText(), '37%');
    assert.equal(brightness.writes, 0);
    await save.click();
    await saved(42);
    await checkAccessibility();
    if (process.env.CARROT_SCREENSHOTS) {
      await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'brightness-' + width + '.png') });
    }
    await page.locator('main .cw-number-field__value').click();
    await dialog.locator('input').fill('37');
    await dialog.locator('.cw-dialog__foot .cw-btn--primary').click();
    await save.click();
    await saved(37);
    assert.equal(brightness.writes, 2);
    if (width === 320) {
      for (const [mode, expected] of [['conflict', 50], ['lost', 55]]) {
        brightness.response = mode;
        await increment.click();
        await save.click();
        await saved(expected, mode === 'lost' ? 'unknown' : 'conflict');
      }
      assert.equal(brightness.writes, 4);
    }
    const star = page.locator('main .detail-header button[aria-pressed]');
    await star.click();
    await page.locator('main .detail-header button[aria-pressed="true"]').waitFor();
    await page.goto(base + '/settings');
    const openAudit = page.getByRole('button', { name: labels.audit, exact: true });
    await openAudit.click();
    await dialog.getByText(labels.missing).waitFor();
    await checkAccessibility();
    const saveReference = dialog.getByRole('button', { name: labels.saveBaseline });
    await saveReference.click();
    if (width === 320) {
      await dialog.getByText(labels.auditConflict).waitFor();
      await dialog.getByRole('button', { name: labels.refresh }).click();
      await saveReference.click();
    }
    await dialog.getByText(labels.same).waitFor();
    await page.keyboard.press('Escape');
    await page.waitForURL(base + '/settings');
    await page.locator('main .cw-page-head button:focus').waitFor();
    audit.history.push({ name: brightness.name, next: 37, prev: 42, source: 'web_ui', ts: 1700000001 });
    await openAudit.click();
    await dialog.getByText(labels.same).waitFor();
    await dialog.locator('summary').click();
    await checkAccessibility();
    await dialog.locator('li a').first().click();
    await checkPage('main .cw-number-field');
    await page.goBack();
    await dialog.getByText(labels.same).waitFor();
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    await page.locator('main a[href="/settings?group=__favorites"]').click();
    await page.locator('main a[href$="&item=' + brightness.name + '"]').click();
    await increment.click();
    await star.click();
    await page.locator('main .detail-header button[aria-pressed="false"]').waitFor();
    assert.ok(await save.isEnabled(), 'unstar preserves the draft');
    await page.goBack();
    await page.getByText(labels.emptyFavorites).waitFor();
    await page.goto(base + '/settings');
    await checkProfiles(page, profiles, labels, checkAccessibility);
    await checkSettingEditors(page, base, settings, labels, checkAccessibility);
    await checkSettingRows(page, base, settings, labels, checkAccessibility);
    assert.deepEqual(favorites, []);
    await checkStock(page, base, stock, checkAccessibility);
    await checkVision(page, base, checkAccessibility);
    await checkModels(page, base, checkAccessibility);
    await checkBackup(page, base, checkAccessibility);
    await checkVehicle(page, base, vehicle, checkAccessibility);
    await checkDestination(page, base, checkAccessibility);
    await checkDriveTools(page, base);
    await checkCamera(page, base);
    await checkDashcam(page, base);
    await checkDrive(page, base, checkAccessibility);
    await checkIntro(page, base, checkAccessibility);
    await checkBluetooth(page, base, checkAccessibility);
    await checkObd(page, base, checkAccessibility);
    await checkSshKeys(page, base, checkAccessibility);
    await checkAssistant(page, base, checkAccessibility);
    await checkDiagnostics(page, base, checkAccessibility);
    await checkPower(page, base, checkAccessibility);
    await checkSystem(page, base, system, checkAccessibility);
    await page.locator('nav a[href="/system"]:visible').click();
    await page.waitForURL(base + '/system');
    await checkUpdate(page, base, update, system, checkAccessibility);
    await checkPreferences(page, base, checkAccessibility);
    await checkNotifications(page, base, checkAccessibility);
    await checkNavigation(page, base);
    await page.locator('.app-theme-toggle').click();
    await dialog.locator('.cw-segmented button').nth(theme === 'dark' ? 1 : 2).click();
    const lang = locale === 'en-US' ? 'ko' : 'en';
    await dialog.locator('.app-sheet-option').nth(lang === 'ko' ? 0 : 1).click();
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    state = 'real';
    await page.goto(base + '/system/terminal');
    await page.waitForURL(base + '/terminal');
    await checkPage('main h1');
    assert.equal(await page.locator('html').getAttribute('lang'), lang);
    assert.equal(await page.locator('html').getAttribute('data-theme'), theme === 'dark' ? 'light' : 'dark');
    await page.goto(base + '/');
    await page.waitForURL(base + '/system');
    await page.goto(base + '/drive/replay/segment-1?analysis=1');
    await page.waitForURL(base + '/logs?video=segment-1&analysis=1');
    await checkPage('.device-connection button:enabled');
    await context.close();
    assert.deepEqual(errors, []);
    console.log('Chrome', browser.version(), width, height, theme, locale, 'demo, device, settings editors and units, audit, favorites, profiles, popular, stock, vehicle, intro, system, ONNX, models, backup, update, preferences, notifications, search, history, focus and axe passed');
  }
} finally {
  lines.close();
  if (server.exitCode === null && server.signalCode === null) {
    const closed = once(server, 'exit');
    server.kill();
    await closed;
  }
  await browser?.close();
}
