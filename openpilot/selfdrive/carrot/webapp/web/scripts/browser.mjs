// Smoke-test actual Vite outputs against the loopback server. Only the static
// files are supplied by the test harness until the server owns them in B09.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { createRequire } from 'node:module';
import { createInterface } from 'node:readline';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright-core';
import { deviceApps, inspectOutput } from './outputs.mjs';

const win = process.platform === 'win32';
const binary = fileURLToPath(new URL(win ? '../../target/x86_64-pc-windows-gnu/release/carrot-web.exe' : '../../target/release/carrot-web', import.meta.url));
const axe = createRequire(import.meta.url).resolve('axe-core/axe.min.js');
const server = spawn(resolve(binary), [], { stdio: ['ignore', 'pipe', 'inherit'] });
const lines = createInterface({ input: server.stdout });
let browser;
try {
  const [line] = await once(lines, 'line', { signal: AbortSignal.timeout(5000) });
  assert.match(line, /^listening http:\/\/127\.0\.0\.1:\d+$/);
  const base = line.slice('listening '.length);
  const files = new Map();
  for (const app of [...deviceApps, 'gallery']) {
    for (const mode of app === 'gallery' ? ['demo'] : ['demo', 'device']) {
      const prefix = '/' + app + '/' + (mode === 'device' ? 'dist-device' : 'dist') + '/';
      for (const [name, path] of inspectOutput(app, mode)) {
        files.set(prefix + name, path);
        if (name === 'index.html') files.set(prefix, path);
      }
    }
  }
  browser = await chromium.launch({ channel: 'chrome', headless: true });
  const errors = [];
  for (const [width, height, theme, locale] of [
    [320, 680, 'light', 'ko-KR'], [844, 390, 'dark', 'zh-CN'], [1280, 800, 'dark', 'en-US'],
  ]) {
    const context = await browser.newContext({ viewport: { width, height }, colorScheme: theme, locale });
    const page = await context.newPage();
    page.setDefaultTimeout(8000);
    page.on('pageerror', error => errors.push(error.name));
    let state = 'real';
    let checks = 0;
    await page.route('**/*', async route => {
      const request = route.request();
      const { origin, pathname } = new URL(request.url());
      if (origin === base && request.method() === 'GET') {
        if (files.has(pathname)) return route.fulfill({ path: files.get(pathname) });
        if (pathname === '/api/v1/capabilities' && request.frame().url().includes('/dist-device/')) {
          checks++;
          assert.ok(!(await request.headerValue('authorization')) && !(await request.headerValue('cookie')));
          if (state === 'offline') return route.fulfill({ status: 503 });
          if (state === 'incompatible') return route.fulfill({ json: { protocol_version: -1 } });
          return route.continue();
        }
      }
      errors.push(origin === base ? 'Unexpected local request ' + pathname : 'External request');
      return route.abort();
    });
    async function checkPage(selector) {
      await page.locator(selector).first().waitFor();
      await page.evaluate(() => document.fonts.ready);
      assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, selector);
    }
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
    for (const app of deviceApps) {
      state = 'offline';
      await page.goto(base + '/' + app + '/dist-device/');
      await checkPage('main button:enabled');
      const status = page.getByRole('status');
      const messages = new Set([await status.textContent()]);
      for (state of ['incompatible', 'real']) {
        await page.getByRole('button').click();
        await page.locator('main button:enabled').waitFor();
        messages.add(await status.textContent());
      }
      assert.equal(messages.size, 3);
      assert.equal(await page.locator('html').getAttribute('data-theme'), theme);
      assert.equal(await page.locator('html').getAttribute('lang'), locale === 'zh-CN' ? 'zh-Hans' : locale.split('-')[0]);
      await page.addScriptTag({ path: axe });
      const issues = await page.evaluate(async () => (await window.axe.run()).violations.map(v => v.id));
      assert.deepEqual(issues, []);
      if (process.env.CARROT_SCREENSHOTS) {
        await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, app + '-' + width + '.png') });
      }
    }
    assert.equal(checks, deviceApps.length * 3);
    await context.close();
    assert.deepEqual(errors, []);
    console.log('Chrome', browser.version(), width, height, theme, locale, 'demo navigation, device discovery and axe passed');
  }
} finally {
  lines.close();
  if (server.exitCode === null) server.kill();
  await browser?.close();
}
