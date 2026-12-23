// Separate browser contexts for the disposable full trial host and its guest listener.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { chromium } from 'playwright-core';
import { checkAccessibility } from './accessibility.mjs';

const base = process.argv[2];
assert.ok(/^http:\/\/127\.0\.0\.1:\d+$/.test(base), 'Expected a loopback trial host');
const browser = await chromium.launch({ channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME });
const logs = [];
const failures = [];
let pin, wrongPin, guestURL;

async function openPage(origin, path, locale) {
  const page = await browser.newPage({
    locale, viewport: { width: 320, height: 720 }, serviceWorkers: 'block',
  });
  page.setDefaultTimeout(6000);
  page.on('console', message => logs.push(message.text()));
  page.on('pageerror', error => {
    logs.push(error.message);
    failures.push('uncaught page error');
  });
  // Leave local requests and real WebSockets untouched.
  await page.route(url => url.origin !== origin, route => {
    failures.push('unexpected HTTP origin');
    return route.abort();
  });
  await page.routeWebSocket(url => url.origin !== origin.replace('http:', 'ws:'), socket => {
    failures.push('unexpected WebSocket origin');
    return socket.close();
  });
  await page.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });
  await page.goto(origin + path);
  return page;
}

async function inspect(page, name) {
  await checkAccessibility(page);
  assert.ok(await page.evaluate(() => [document.documentElement,
    ...document.querySelectorAll('main, dialog[open], .cw-dialog__body, .cw-dialog__foot')]
    .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'support-' + name + '-320.png'),
    animations: 'disabled', mask: [page.locator('.support-url, .support-pin, #guest-pin')],
  });
}

try {
  const owner = await openPage(base, '/terminal', 'ko-KR');
  await owner.locator('[data-terminal=connected]').waitFor();
  await owner.locator('.support-open button').click();
  const dialog = owner.locator('.support-dialog');
  const start = dialog.locator('.support-start');
  await start.waitFor();
  const recovery = 'http://127.0.0.1:6999/';
  const recoveryLink = dialog.locator('.cw-dialog__head .terminal-recovery-link');
  assert.equal(await recoveryLink.getAttribute('href'), recovery);
  await inspect(owner, 'setup');
  await start.click();
  const link = dialog.locator('.support-url');
  const code = dialog.locator('.support-pin');
  guestURL = await link.inputValue();
  pin = await code.inputValue();
  assert.ok(await recoveryLink.getAttribute('href') === recovery
    && await dialog.locator('.terminal-recovery-address').inputValue() === recovery, 'Recovery must remain separate from support');
  assert.ok(/^\d{6}$/.test(pin), 'Expected a six-digit PIN');
  assert.ok(/^http:\/\/127\.0\.0\.1:\d+\/support\/terminal\/[\w-]+$/.test(guestURL), 'Unexpected guest URL');
  const { origin, pathname } = new URL(guestURL);
  assert.notEqual(origin, base);
  assert.ok(await link.evaluate(input => input.readOnly) && await code.evaluate(input => input.readOnly));

  const guest = await openPage(origin, pathname, 'en-US');
  const field = guest.locator('#guest-pin');
  const join = guest.locator('.guest-join');
  await field.waitFor();
  await inspect(guest, 'login');
  wrongPin = (pin[0] === '0' ? '1' : '0') + pin.slice(1);
  await field.fill(wrongPin);
  await join.click();
  const denied = guest.locator('#guest-error[data-code=forbidden]');
  await denied.waitFor();
  const errorText = await denied.innerText();
  assert.ok(!errorText.includes(wrongPin) && !errorText.includes(pin), 'PIN in guest error');
  assert.ok((await field.inputValue()) === '', 'PIN retained after denial');
  assert.ok(!await guest.locator('.guest-status').isVisible());
  await field.fill(pin);
  await join.click();
  await guest.locator('#guest-mode[data-mode=approve_each]').waitFor();
  await guest.locator('#guest-control[data-control=true]').waitFor({ state: 'attached' });
  await guest.locator('#guest-time').waitFor();

  const pending = dialog.locator('.support-pending [data-request-id]');
  for (const [action, decision, outcome] of [['status', 'reject', 'rejected'], ['size', 'approve', 'approved']]) {
    await guest.locator('.guest-' + action).click();
    await guest.locator('#guest-pending[data-action=' + action + ']').waitFor();
    await pending.waitFor();
    const positions = await pending.locator('button').evaluateAll(buttons => buttons.map(b => b.getBoundingClientRect().top));
    assert.equal(positions[0], positions[1], 'approval buttons should be side by side');
    assert.ok(await pending.getAttribute('data-request-id'));
    assert.ok((await code.inputValue()) === pin, 'PIN changed on owner update');
    if (action === 'status') await Promise.all([inspect(owner, 'pending'), inspect(guest, 'request')]);
    await pending.locator('.support-' + decision).click();
    const result = guest.locator('#guest-result[data-action=' + action + '][data-outcome=' + outcome + ']');
    await result.waitFor();
    await pending.waitFor({ state: 'hidden' });
    if (action === 'status') {
      assert.equal(await result.getAttribute('data-alive'), null);
      assert.equal(await result.getAttribute('data-clients'), null);
    } else {
      const response = await owner.request.get(base + '/api/v1/terminal/status', {
        headers: { Origin: base }, maxRedirects: 0,
      });
      assert.equal(response.status(), 200);
      const { cols, rows } = await response.json();
      assert.equal(await result.getAttribute('data-cols'), String(cols));
      assert.equal(await result.getAttribute('data-rows'), String(rows));
      assert.ok((await result.innerText()).includes(cols + ' × ' + rows), 'Missing terminal dimensions');
      await inspect(guest, 'approved');
    }
  }

  await dialog.locator('.support-stop').click();
  await guest.locator('#guest-closed[data-reason=stopped]').waitFor();
  await start.waitFor();
  assert.equal(await code.count(), 0);
  await dialog.locator('.support-close').click();
  await dialog.waitFor({ state: 'hidden' });
  assert.ok(!logs.some(line => line.includes(pin) || line.includes(wrongPin)), 'PIN in browser log');
  assert.deepEqual(failures, []);
  console.log('Support browser passed: PIN retry, rejection, terminal size approval, stop, mobile and axe');
} catch (error) {
  // Playwright call logs may include fill values, selectors or navigation URLs.
  let message = error.message;
  for (const secret of [pin, wrongPin, guestURL]) if (secret) message = message.replaceAll(secret, '[redacted]');
  throw new Error(message);
} finally {
  await browser.close();
}
