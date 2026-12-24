// Drive the same synchronous WebView calls and result polling as MainActivity.
import assert from 'node:assert/strict';
import { randomBytes } from 'node:crypto';
import { createRequire } from 'node:module';
import { join } from 'node:path';
import { chromium } from 'playwright-core';
import { checkAccessibility } from './accessibility.mjs';

const nonce = () => randomBytes(32).toString('base64url');

export async function checkPhoneVoice(baseURL, grants) {
  assert.match(baseURL, /^http:\/\/127\.0\.0\.1:\d+$/);
  const browser = await chromium.launch({ channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME });
  try {
    const page = await browser.newPage({ baseURL, locale: 'ko-KR', viewport: { width: 320, height: 740 } });
    page.setDefaultTimeout(8000);
    const errors = [];
    page.on('pageerror', error => errors.push(error.message));
    const requests = [];
    page.on('request', request => {
      if (request.method() === 'POST' && request.url().includes('/assistant/')) {
        const body = request.postDataJSON();
        if (body.action === 'execute') requests.push(body.command.operation);
      }
    });
    const name = 'ShowCustomBrightness';
    await page.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });
    await page.goto('/settings/DISPLAY?group=DISP_BRIGHT&item=' + name);
    const current = page.locator('dialog[open] dd').first();
    await current.filter({ hasText: '50%' }).waitFor();
    const send = (method, args, id, ttl = 5000) => page.evaluate(({ method, args, id, ttl }) =>
      window.CarrotLocalVoice[method](...args, id, Date.now() + ttl), { method, args, id, ttl });
    async function call(method, args, id = nonce()) {
      assert.ok(await send(method, args, id), method);
      const handle = await page.waitForFunction(id => window.CarrotLocalVoice.result(id), id);
      return handle.jsonValue();
    }
    assert.equal(await send('setValue', [name, 55], nonce(), -1), false);
    assert.equal(await send('start', ['unexpected'], nonce()), false);
    assert.equal((await call('setValue', [name, 55])).status, 'permission');
    assert.equal(await call('start', ['lane_left']), 'permission');
    assert.deepEqual(requests, []);
    await page.evaluate(({ settings, drive }) => {
      localStorage.setItem('carrot-assistant-settings-v1', settings);
      localStorage.setItem('carrot-assistant-drive-v1', drive);
    }, { settings: grants.settings, drive: grants.drive });
    const search = nonce();
    const found = await call('findSettings', [name], search);
    // The search opens over the setting that is already on screen.
    const dialog = page.locator('dialog[open]').filter({ has: page.locator('.palette-body') });
    const links = dialog.getByRole('link');
    await links.first().waitFor();
    assert.equal(found.status, 'found');
    assert.ok(found.firstKo && found.firstEn);
    assert.equal(found.total, await links.count());
    assert.ok((await links.first().getAttribute('href')).endsWith('&item=' + name));
    await checkAccessibility(page);
    const body = dialog.locator('.cw-dialog__body');
    assert.ok(await body.evaluate(node => node.scrollWidth <= node.clientWidth), 'phone search clipped horizontally');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({ path: join(process.env.CARROT_SCREENSHOTS, 'voice.png') });

    const id = nonce();
    const selection = [search, 1, 55, 'ko'];
    const result = await call('setResultValue', selection, id);
    assert.deepEqual(result, { status: 'applied', current: 55, label: found.firstKo });
    assert.deepEqual(await call('setResultValue', selection, id), result);
    assert.deepEqual(requests, ['read', 'prepare', 'commit']);
    // Change the results between the server's prepare and the browser's commit.
    const path = baseURL + '/api/v1/assistant/settings';
    const edit = async route => {
      const response = await route.fetch();
      if (route.request().postDataJSON().command.operation === 'prepare') {
        await dialog.locator('input').fill('sound');
      }
      await route.fulfill({ response });
    };
    await page.route(path, edit);
    const interrupted = await call('setResultValue', [search, 1, 60, 'ko']);
    await page.unroute(path, edit);
    assert.equal(interrupted.status, 'unverified');
    assert.deepEqual(requests.slice(3), ['read', 'prepare']);
    assert.equal((await call('setResultValue', selection)).status, 'no_result');
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    await current.filter({ hasText: '55%' }).waitFor();
    assert.equal((await call('setValue', [name, 55])).status, 'unchanged');
    assert.equal((await call('setValue', [found.firstKo, 9999])).status, 'range');
    assert.equal((await call('setValue', ['no such setting', 42])).status, 'unknown');
    assert.equal((await call('setValue', [name, 50])).status, 'applied');
    await current.filter({ hasText: '50%' }).waitFor();
    assert.equal(await call('start', ['lane_right']), 'unverified');
    assert.equal(await call('start', ['lane_right']), 'duplicate');
    assert.equal(requests.filter(x => x === 'execute').length, 1);
    assert.equal(await call('start', ['blinker_settings']), 'opened');
    await page.waitForURL(/&item=AutoBlinkerControl$/);
    await page.goBack();
    await current.filter({ hasText: '50%' }).waitFor();
    assert.deepEqual(errors, []);
    console.log('Android voice calls, displayed order, confirmed writes, stale results and return passed');
  } finally {
    await browser.close();
  }
}
