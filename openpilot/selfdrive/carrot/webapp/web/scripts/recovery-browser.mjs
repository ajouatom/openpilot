import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { createServer } from 'node:http';
import { chromium } from 'playwright-core';

const recovery = 'http://127.0.0.1:6999/';
const recoveryHost = new URL(recovery).host;

// Observe both clipboard paths without reading or overwriting the host clipboard.
function mockClipboard(denied) {
  window.copyAttempts = [];
  Object.defineProperty(navigator, 'clipboard', { value: {
    async writeText(value) {
      window.copyAttempts.push(value);
      if (denied) throw new DOMException('Denied', 'NotAllowedError');
    },
  } });
  document.execCommand = command => {
    if (command !== 'copy') return false;
    const input = document.activeElement;
    window.copyAttempts.push(input.value.slice(input.selectionStart, input.selectionEnd));
    return !denied;
  };
}

async function checkPage(context, base, requests, marker, seeded) {
  const page = await context.newPage();
  await page.addInitScript(mockClipboard, seeded);
  const source = new URL('/terminal', base);
  source.username = marker;
  source.password = marker;
  source.hash = marker;
  source.searchParams.set('token', marker);
  await page.goto(source.href);
  await page.locator('[data-terminal=unsupported]').waitFor();
  const link = page.locator('a.terminal-recovery-link');
  await link.waitFor();
  assert.ok(await link.evaluate((a, expected) => a.href === expected && a.target === '_blank'
    && a.relList.contains('noreferrer') && a.referrerPolicy === 'no-referrer', recovery), 'Unsafe recovery link');
  const field = page.locator('.terminal-recovery-address');
  await field.waitFor();
  assert.ok(await field.evaluate((input, expected) => input.readOnly && input.value === expected, recovery));
  await page.locator('button.terminal-recovery-copy').click();
  await page.waitForFunction(() => window.copyAttempts.length > 0 && document.querySelector('.terminal-recovery-feedback').textContent.trim());
  assert.ok(await page.evaluate(expected => window.copyAttempts.every(v => v === expected), recovery), 'Unsafe clipboard data');
  if (seeded) {
    const selected = await field.evaluate(input => document.activeElement === input && input.selectionStart === 0
      && input.selectionEnd === input.value.length);
    assert.ok(selected, 'Manual copy selection missing');
  }
  assert.equal((await context.cookies()).length, 0, 'Trial host issued a cookie');
  // Cookies are host/path scoped. A pre-existing root cookie will cross ports.
  if (seeded) await context.addCookies([{ name: 'probe', value: marker, url: base + '/', httpOnly: true }]);
  assert.equal(requests.length, 0, 'Recovery contact before an explicit click');
  const [popup] = await Promise.all([context.waitForEvent('page'), link.click()]);
  await popup.waitForLoadState();
  assert.ok(popup.url() === recovery && await popup.evaluate(() => !document.referrer && window.opener === null));
  assert.equal(requests.length, 1, 'Expected one recovery navigation');
  const request = requests.shift();
  assert.ok(request.method === 'GET' && request.url === recovery && request.headers.host === recoveryHost);
  const headers = request.headersDistinct;
  assert.ok(!headers.referer && !headers.authorization && !headers['proxy-authorization'], 'Credential or referrer forwarded');
  assert.ok(seeded ? headers.cookie?.length === 1 && headers.cookie[0] === 'probe=' + marker : !headers.cookie,
    'Unexpected cross-port cookie behavior');
}

export async function checkRecovery(base) {
  assert.ok(/^http:\/\/127\.0\.0\.1:\d+$/.test(base) && new URL(base).origin === base);
  assert.ok(!['6999', '7000'].includes(new URL(base).port));
  const marker = randomUUID();
  const requests = [];
  let browser, probe, verified = false;
  // This HTTP proxy terminates requests locally and has no forwarding path.
  // Only the disposable Rust server bypasses it, including for new tabs.
  const capture = createServer((req, res) => {
    if (req.url === probe) verified = true;
    else if (req.headers.host === recoveryHost) requests.push(req);
    else return res.writeHead(403).end();
    res.writeHead(200, { 'Content-Type': 'text/html', 'Cache-Control': 'no-store' });
    res.end('<link rel="icon" href="data:,"><title>Recovery probe</title>');
  });
  capture.on('connect', (_req, socket) => socket.destroy());
  try {
    capture.listen(0, '127.0.0.1');
    await once(capture, 'listening');
    const { port } = capture.address();
    assert.ok(port !== 6999 && port !== 7000);
    const proxy = 'http://127.0.0.1:' + port;
    probe = proxy + '/probe';
    browser = await chromium.launch({
      channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME,
      args: [
        '--proxy-server=' + proxy, '--proxy-bypass-list=<-loopback>;' + new URL(base).host,
        // Fail closed if Chrome ever tries to resolve either service directly.
        '--host-resolver-rules=MAP ' + recoveryHost + ' ~NOTFOUND, MAP 127.0.0.1:7000 ~NOTFOUND',
      ],
    });
    for (const seeded of [false, true]) {
      const context = await browser.newContext({ serviceWorkers: 'block' });
      context.setDefaultTimeout(8000);
      // A direct request would have origin-form "/probe", never the absolute URI.
      const test = await context.newPage();
      await test.goto(probe);
      assert.ok(verified, 'Loopback proxy bypassed');
      verified = false;
      await test.close();
      let blocked = false;
      await context.route(url => url.origin !== base && url.href !== recovery, route => {
        blocked = true;
        return route.abort();
      });
      await context.routeWebSocket(url => url.origin !== base.replace('http:', 'ws:'), socket => {
        blocked = true;
        return socket.close();
      });
      const cookies = [];
      context.on('response', response => cookies.push(response.headerValue('set-cookie')));
      await checkPage(context, base, requests, marker, seeded);
      assert.ok(!(await Promise.all(cookies)).some(value => value !== null), 'Unexpected Set-Cookie header');
      assert.ok(!blocked, 'Unexpected request during recovery');
      await context.close();
    }
  } catch (error) {
    throw new Error(error.message.replaceAll(marker, '[redacted]'));
  } finally {
    await browser?.close();
    capture.close();
    capture.closeAllConnections();
  }
}
