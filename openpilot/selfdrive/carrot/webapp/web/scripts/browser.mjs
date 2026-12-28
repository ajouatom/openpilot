import { checkAccessibility as inspectPage } from './accessibility.mjs';
// Serve packaged device pages and the catalog directly from Rust. The harness
// supplies demo files, failure responses and synthetic device settings.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { createRequire } from 'node:module';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';
import { basename, join, resolve } from 'node:path';
import { copyFileSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { checkStatic } from './static-browser.mjs';
import { stageStatic } from '../../deploy/static.mjs';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { deviceApps, inspectOutput } from './outputs.mjs';
import { checkNavigation } from './navigation-browser.mjs';
import { settingsTrial, checkRecentChanges, checkSettingEditors, checkSettingHistory, checkSettingsJson } from './settings-browser.mjs';
import { checkSettingRows } from './settings-rows-browser.mjs';
import { typeComposed } from './ime.mjs';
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
import { checkNaviReconnect } from './navi-reconnect-browser.mjs';
import { checkPower } from './power-browser.mjs';
import { checkAssistant } from './assistant-browser.mjs';
import { checkDiagnostics } from './diagnostics-browser.mjs';
import { checkTerminal } from './terminal-browser.mjs';
import { checkSshKeys } from './ssh-keys-browser.mjs';
import { checkObd } from './obd-browser.mjs';
import { checkShift } from './shift-browser.mjs';
import { checkMount } from './mount-browser.mjs';
import { checkBluetooth } from './bluetooth-browser.mjs';
import { checkDashcam } from './dashcam-browser.mjs';
import { checkDriveTools } from './drive-tools-browser.mjs';
import { checkDrive } from './drive-browser.mjs';
import { checkIntro } from './intro-browser.mjs';
import { copy as settingsCopy } from '../apps/web/src/device/settings/labels.ts';
import { reduceStream } from '../packages/protocol/src/stream.ts';

// Local runs may narrow the work. CI leaves these unset and covers everything.
//   CARROT_BROWSER_WIDTHS=320,1280   CARROT_BROWSER_CHECKS=logs,update
//   CARROT_WEB_LINUX=<Linux path>    run the current server through WSL
const list = name => {
  const items = process.env[name]?.split(',').filter(Boolean);
  return items?.length ? items : undefined;
};
const widths = list('CARROT_BROWSER_WIDTHS')?.map(Number);
const selected = list('CARROT_BROWSER_CHECKS');
const linux = process.env.CARROT_WEB_LINUX;
const win = process.platform === 'win32';
const binary = fileURLToPath(new URL(win ? '../../target/x86_64-pc-windows-gnu/release/carrot-web.exe' : '../../target/release/carrot-web', import.meta.url));
const axe = createRequire(import.meta.url).resolve('axe-core/axe.min.js');
const dir = mkdtempSync(join(tmpdir(), 'carrot-web-'));
process.on('exit', () => rmSync(dir, { recursive: true, force: true, maxRetries: 3 }));
const executable = join(dir, basename(binary));
if (!linux) copyFileSync(binary, executable);
const packaged = stageStatic(dir);
// The shell ends the server when this process closes its input.
const server = linux
  ? spawn('wsl.exe', ['--cd', dir, '--exec', 'bash', '-c',
    'cp "$1" ./carrot-web && { ./carrot-web & pid=$!; cat >/dev/null; kill $pid; wait $pid; }', 'server', linux],
  { stdio: ['pipe', 'pipe', 'inherit'] })
  : spawn(executable, [], { stdio: ['ignore', 'pipe', 'inherit'] });
const lines = createInterface({ input: server.stdout });
let browser;
try {
  const [line] = await once(lines, 'line', { signal: AbortSignal.timeout(linux ? 20000 : 5000) });
  assert.match(line, /^listening http:\/\/127\.0\.0\.1:\d+$/);
  const base = line.slice('listening '.length);
  // Windows forwards a new WSL port shortly after the server announces it.
  for (let i = 0; linux && i < 50 && !await fetch(base).catch(() => null); i++) await delay(100);
  await checkStatic(base, dir, packaged);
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
  ].filter(([width]) => !widths || widths.includes(width))) {
    const context = await browser.newContext({ viewport: { width, height }, colorScheme: theme, locale, hasTouch: width === 320 });
    const page = await context.newPage();
    page.setDefaultTimeout(8000);
    page.on('pageerror', error => errors.push(error.name));
    let state = 'real';
    await checkTerminal(page, base, theme, locale);
    let checks = 0;
    let snapshots = 0;
    const ran = [];
    const run = async (name, test) => {
      if (selected && !selected.includes(name)) return;
      await test();
      ran.push(name);
    };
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
      baseline_ts: null, baseline_code: null, can_save: true, differences: [],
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
        if (pathname === '/api/v1/settings/value' || pathname === '/api/v1/settings/unit' || pathname === '/api/v1/settings/unit/import') return settings.respond(route, pathname);
        if (pathname === '/api/v1/settings/history') return settings.history(route);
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
            data.supported_features.push(...settings.features, 'record_job_notice', 'settings_audit', 'settings_history', 'save_settings_baseline', 'set_setting_favorite',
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
            data.profile = profiles.active();
            data.history_restarted = 1700000000;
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
        // Features of the installed server, which does not run here.
        if (/^\/api\/(?!v1\/)/.test(pathname)) return route.fulfill({ status: 503 });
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
        await checkPage('main [data-group$="group=STEER"]');
        if (process.env.CARROT_SCREENSHOTS) {
          await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'settings-' + width + '.png'), animations: 'disabled' });
        }
        await page.locator('main [data-group$="group=STEER"]').click();
        await page.locator('main [data-setting="AutoTurnControl"] .setting-row__main').click();
        await page.locator('dialog[open] .setting-dialog__links button').first().click();
        await page.waitForURL(/item=AutoTurnControl.+$/);
        await page.goBack();
        await page.locator('dialog[open]').waitFor({ state: 'hidden' });
        await page.locator('main [data-setting="AutoTurnControlSpeedTurn"] .setting-row__main').click();
        await checkPage('dialog[open] dd');
        assert.doesNotMatch(await page.locator('dialog[open] dd').first().innerText(), /\d/);
        const facts = page.locator('dialog[open] .setting-dialog__kv dd');
        assert.equal(await facts.count(), 3);
        assert.match(await facts.last().innerText(), / – /);
        if (process.env.CARROT_SCREENSHOTS) {
          await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'value-' + width + '.png') });
        }
        assert.equal(snapshots, 1);
        await checkAccessibility();
        await page.goBack();
        await page.locator('dialog[open]').waitFor({ state: 'hidden' });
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
    const ime = await page.context().newCDPSession(page);
    for (const [drafts, text] of [[['ㅎ', '하', '한'], '한'], [['ㄱ', '그', '글'], '글'], [['n', 'ni'], '你'], [['か', 'かn'], '感']]) {
      await typeComposed(ime, drafts, text);
    }
    assert.equal(await dialog.locator('input').inputValue(), '한글你感');
    await ime.detach();
    await dialog.locator('input').fill('NNFF');
    await dialog.locator('a[data-reveal=NNFF]').click();
    // It has no row in any list, so its window opens.
    await checkPage('dialog[open] dd');
    assert.match(page.url(), /item=NNFF$/);
    await page.goBack();
    await page.waitForURL(base + '/system');
    state = 'unsupported';
    const before = snapshots;
    const detail = base + '/settings/DRIVING?group=STEER&item=AutoTurnControlSpeedTurn';
    await page.goto(detail);
    const retrySettings = page.locator('.device-connection[data-state="connected"] button:enabled');
    await retrySettings.waitFor();
    assert.equal(snapshots, before);
    state = 'missing';
    await retrySettings.click();
    // The page says what failed and reads the settings again itself.
    const failed = page.locator('.device-settings__error[role=alert]');
    await failed.getByRole('button').waitFor();
    await checkAccessibility();
    assert.equal(snapshots, before + 1);
    state = 'imperial';
    await failed.getByRole('button').click();
    await checkPage('dialog[open] dd');
    assert.equal(await page.locator('dialog[open] dd').first().innerText(), '49.71 mph');
    // Without versions nothing can be saved. The controls only show the values.
    assert.ok(await page.locator('.setting-row .cw-number-field').count());
    assert.equal(await page.locator('.setting-row__control :is(button, input):enabled').count(), 0);
    state = 'trial';
    const brightnessList = '/settings/DISPLAY?group=DISP_BRIGHT';
    await page.goto(base + brightnessList + '&item=' + brightness.name);
    const row = page.locator('main [data-setting="' + brightness.name + '"]');
    const labels = settingsCopy[await page.locator('html').getAttribute('lang')];
    const increment = row.locator('.cw-number-field__btn').last();
    const current = row.locator('.cw-number-field__value');
    const saved = async (value, problem) => {
      await current.filter({ hasText: String(value) }).waitFor();
      if (problem) await row.getByRole('alert').filter({ hasText: labels[problem] }).waitFor();
      else assert.equal(await row.getByRole('alert').count(), 0);
    };
    const written = async count => {
      while (brightness.writes < count) await page.waitForResponse(base + '/api/v1/settings/value');
      assert.equal(brightness.writes, count);
    };
    await checkPage('dialog[open] dd');
    await checkPopular(page, popular, settings, checkAccessibility);
    // A direct link has no row that opened it. Focus still lands on the setting's own row.
    await page.keyboard.press('Escape');
    await page.waitForURL(base + brightnessList);
    await row.locator('.setting-row__main:focus').waitFor();
    await increment.click();
    await saved(42);
    await written(3);
    await checkAccessibility();
    if (process.env.CARROT_SCREENSHOTS) {
      await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'brightness-' + width + '.png') });
    }
    await current.click();
    await dialog.locator('input').fill('37');
    await dialog.locator('.cw-dialog__foot .cw-btn--primary').click();
    await saved(37);
    await written(4);
    if (width === 320) {
      for (const [mode, expected] of [['conflict', 50], ['lost', 55]]) {
        brightness.response = mode;
        await increment.click();
        await saved(expected, mode === 'lost' ? 'unknown' : 'conflict');
      }
      assert.equal(brightness.writes, 6);
      brightness.response = 'ok';
    }
    await checkSettingHistory(page, base, settings, brightness, labels, checkAccessibility);
    const star = row.locator('.setting-row__favorite');
    await Promise.all([page.waitForResponse(base + '/api/v1/settings/favorites'), star.click()]);
    await star.and(page.locator('[aria-pressed=true]')).waitFor();
    await page.goto(base + '/settings');
    // Shown once after the damaged history was set aside.
    const notice = page.locator('.device-settings__notice');
    await notice.waitFor();
    await notice.getByRole('button').click();
    await notice.waitFor({ state: 'hidden' });
    await page.reload();
    await page.locator('main .cw-page-head__control').waitFor();
    assert.equal(await notice.count(), 0);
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
    await dialog.getByText(labels.referenceSaved).waitFor();
    await checkSettingsJson(page, base, labels, checkAccessibility);
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    assert.equal(page.url(), base + '/settings');
    await openAudit.and(page.locator(':focus')).waitFor();
    await openAudit.click();
    await dialog.getByText(labels.same).waitFor();
    await dialog.locator('summary').filter({ hasText: labels.history }).click();
    await checkRecentChanges(page, settings, checkAccessibility);
    await dialog.locator('li button').first().click();
    await checkPage('dialog[open] dd');
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    await page.waitForURL(base + '/settings');
    await page.locator('main [data-group="/settings?group=__favorites"]').click();
    await Promise.all([page.waitForResponse(base + '/api/v1/settings/favorites'), star.click()]);
    await page.getByText(labels.emptyFavorites).waitFor();
    await page.goto(base + '/settings');
    await run('settings', async () => {
      await checkProfiles(page, profiles, labels, checkAccessibility);
      await checkSettingEditors(page, base, settings, labels, checkAccessibility);
      await checkSettingRows(page, base, settings, labels, checkAccessibility);
    });
    assert.deepEqual(favorites, []);
    await run('stock', () => checkStock(page, base, stock, checkAccessibility));
    await run('vision', () => checkVision(page, base, checkAccessibility));
    await run('models', () => checkModels(page, base, checkAccessibility));
    await run('backup', () => checkBackup(page, base, checkAccessibility));
    await run('vehicle', () => checkVehicle(page, base, vehicle, checkAccessibility));
    await run('destination', () => checkDestination(page, base, checkAccessibility));
    await run('navi', () => checkNaviReconnect(page, base, checkAccessibility));
    await run('drive-tools', () => checkDriveTools(page, base));
    await run('logs', () => checkDashcam(page, base));
    await run('drive', () => checkDrive(page, base, checkAccessibility));
    await run('intro', () => checkIntro(page, base, checkAccessibility));
    await run('bluetooth', () => checkBluetooth(page, base, checkAccessibility));
    await run('obd', () => checkObd(page, base, checkAccessibility));
    await run('shift', () => checkShift(page, base, checkAccessibility));
    await run('mount', () => checkMount(context, base, inspectPage, axe));
    await run('ssh-keys', () => checkSshKeys(page, base, checkAccessibility));
    await run('assistant', () => checkAssistant(page, base, checkAccessibility));
    await run('diagnostics', () => checkDiagnostics(page, base, checkAccessibility));
    await run('power', () => checkPower(page, base, checkAccessibility));
    await run('system', () => checkSystem(page, base, system, checkAccessibility));
    await page.locator('nav a[href="/system"]:visible').click();
    await page.waitForURL(base + '/system');
    await run('update', () => checkUpdate(page, base, update, system, checkAccessibility));
    await run('preferences', () => checkPreferences(page, base, checkAccessibility));
    await run('notifications', () => checkNotifications(page, base, checkAccessibility));
    await run('navigation', () => checkNavigation(page, base));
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
    console.log('Chrome', browser.version(), width, height, theme, locale, 'shell, audit, favorites, search, history, focus and axe passed with', ran.join(', ') || 'no area checks');
    if (selected) assert.deepEqual(selected.filter(name => !ran.includes(name)), [], 'unknown browser checks');
  }
} finally {
  lines.close();
  if (server.exitCode === null && server.signalCode === null) {
    const closed = once(server, 'exit');
    if (linux) server.stdin.end();
    else server.kill();
    await closed;
  }
  await browser?.close();
}
