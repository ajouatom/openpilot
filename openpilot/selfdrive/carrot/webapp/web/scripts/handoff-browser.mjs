import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { chromium } from 'playwright-core';
import { messages } from '../apps/web/src/handoff/messages.ts';
import { checkAccessibility } from './accessibility.mjs';

const axe = createRequire(import.meta.url).resolve('axe-core/axe.min.js');
const html = await readFile(new URL('../apps/web/dist-handoff/index.html', import.meta.url), 'utf8');
const marker = '<script id="carrotAssetManifest" type="application/json"></script>';
assert.equal(html.split(marker).length, 2, 'Expected one legacy manifest slot');
// CI supplies the actual HTML rendered by the old process after Git Pull.
const body = process.argv[2] ? await readFile(process.argv[2], 'utf8')
  : html.replace(marker, marker.replace('</script>', '{"schemaVersion":1,"assets":[]}</script>'));
const home = 'http://handoff.invalid:7000/';
const reboot = home + 'api/reboot';
const health = home + 'api/v1/health';
const ready = { json: { server_build_id: 'next-build' } };

async function run(browser, width, height, colorScheme, locale, lang, outcome, preferences) {
  const context = await browser.newContext({
    viewport: { width, height }, colorScheme, locale, hasTouch: width === 320,
    offline: true, serviceWorkers: 'block',
  });
  context.setDefaultTimeout(8000);
  const errors = [];
  const calls = [];
  const pending = Promise.withResolvers();
  let probe = { contentType: 'text/html', body: '<title>Legacy server</title>' };
  // Fulfill the entire flow in memory. Never forward a request to a device.
  await context.routeWebSocket('**/*', socket => {
    errors.push(socket.url());
    return socket.close();
  });
  await context.route('**/*', route => {
    const request = route.request();
    const url = request.url();
    if (request.method() === 'GET' && url === home && request.isNavigationRequest()) {
      if (calls.length && probe !== ready) errors.push('Navigation before readiness');
      calls.push('home');
      return route.fulfill({ contentType: 'text/html', body: calls.length === 1 ? body : '<main id="next"></main>' });
    }
    if (request.method() === 'POST' && url === reboot && request.postData() === null) {
      calls.push('reboot');
      return pending.promise.then(() => outcome === 'disconnected' ? route.abort('connectionreset')
        : route.fulfill({ status: outcome === 'denied' ? 403 : 200, json: { ok: outcome !== 'rejected' } }));
    }
    if (request.method() === 'GET' && url === health) {
      calls.push('health');
      return route.fulfill(probe);
    }
    errors.push(request.method() + ' ' + url);
    return route.abort();
  });
  const page = await context.newPage();
  page.on('pageerror', error => errors.push(error.message));
  const dialogs = [];
  page.on('dialog', dialog => {
    dialogs.push([dialog.type(), dialog.message()]);
    return dialogs.length === 2 ? dialog.accept() : dialog.dismiss();
  });
  if (preferences) await page.addInitScript(values => Object.assign(localStorage, values), preferences);
  await page.addInitScript({ path: axe });
  await page.clock.install();
  await page.goto(home);
  const historyLength = await page.evaluate(() => history.length);
  const copy = messages[lang];
  const restart = page.getByRole('button', { name: copy.restart, exact: true });
  const check = page.getByRole('button', { name: copy.check, exact: true });
  const state = async key => {
    await page.locator('main[data-state="' + key + '"]').waitFor();
    assert.equal(await page.getByRole('status').textContent(), copy[key]);
  };
  const inspect = async () => {
    await checkAccessibility(page);
    assert.ok(await page.evaluate(() => [document.documentElement, ...document.querySelectorAll('main, button')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'Horizontal overflow');
  };
  await state('idle');
  assert.equal(await page.locator('html').getAttribute('lang'), lang);
  assert.equal(await page.locator('html').getAttribute('data-theme'), preferences?.['cw-device-theme-mode'] ?? colorScheme);
  assert.equal(await page.locator('h1').textContent(), copy.title);
  await inspect();
  await page.keyboard.press('Tab');
  assert.ok(await restart.evaluate(button => button === document.activeElement));
  await page.keyboard.press('Enter');
  await state('idle');
  assert.deepEqual(calls, ['home']);
  const sent = page.waitForRequest(reboot);
  await page.keyboard.press('Enter');
  await sent;
  await state('sending');
  assert.ok(await restart.isDisabled());
  await restart.evaluate(button => button.click());
  assert.deepEqual(dialogs, [['confirm', copy.confirm], ['confirm', copy.confirm]]);

  if (outcome === 'denied' || outcome === 'rejected') {
    pending.resolve();
    await state('rejected');
    await page.clock.fastForward(6000);
    assert.deepEqual(calls, ['home', 'reboot']);
    assert.ok(await restart.isEnabled());
    await restart.click(); // A manual retry still requires a new confirmation.
    assert.equal(dialogs.length, 3);
    probe = outcome === 'denied' ? { status: 503, ...ready } : { json: { server_build_id: '  ' } };
    await check.click();
    await state('unavailable');
    assert.equal(await page.getByRole('link', { name: copy.recovery }).evaluate(link => link.href), 'http://handoff.invalid:6999/');
    await inspect();
    assert.deepEqual(calls, ['home', 'reboot', 'health']);
  } else {
    const first = page.waitForResponse(health);
    pending.resolve();
    await (await first).finished();
    await state(outcome === 'disconnected' ? 'uncertain' : 'waiting');
    await inspect();
    assert.ok(await restart.isDisabled());
    assert.deepEqual(calls, ['home', 'reboot', 'health']);
    probe = ready;
    await page.clock.fastForward(6000);
    await page.locator('#next').waitFor({ state: 'attached' });
    assert.equal(await page.evaluate(() => history.length), historyLength, 'Handoff must replace the history entry');
    assert.deepEqual(calls, ['home', 'reboot', 'health', 'health', 'home']);
  }
  assert.deepEqual(errors, []);
  await context.close();
  console.log('Chrome handoff passed', width, height, colorScheme, locale, outcome);
}

const browser = await chromium.launch({
  channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME, args: ['--host-resolver-rules=MAP * ~NOTFOUND'],
});
try {
  await run(browser, 320, 680, 'light', 'ko-KR', 'ko', 'rejected');
  await run(browser, 844, 390, 'dark', 'zh-CN', 'zh-Hans', 'disconnected');
  await run(browser, 1280, 800, 'dark', 'en-US', 'en', 'accepted');
  await run(browser, 320, 680, 'light', 'en-US', 'ko', 'denied', {
    'cw-device-locale': 'ko', 'cw-device-theme-mode': 'dark',
  });
} finally {
  await browser.close();
}
