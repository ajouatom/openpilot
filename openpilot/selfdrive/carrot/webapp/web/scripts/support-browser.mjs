// Separate browser contexts for the disposable full trial host and its guest listener.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { choose, launch } from './engine.mjs';
import { ownerLabels } from '../apps/web/src/device/terminal/owner-labels.ts';
import { checkAccessibility } from './accessibility.mjs';

const base = process.argv[2];
assert.ok(/^http:\/\/127\.0\.0\.1:\d+$/.test(base), 'Expected a loopback trial host');
const browser = await launch();
const logs = [];
const failures = [];
const owners = [];
const terminals = [];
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
  page.on('websocket', socket => {
    const path = new URL(socket.url()).pathname;
    if (path === '/api/v1/support/stream') owners.push(socket);
    if (path === '/api/v1/terminal/stream') terminals.push(socket);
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

// The prompt is as long as the folder's name, so a line can go on in the next row.
const shows = (page, text, shown = true) => page.waitForFunction(([text, shown]) => {
  const squeeze = value => value.replace(/\s/g, '');
  const rows = document.querySelector('.terminal-screen .xterm-rows');
  return rows && squeeze(rows.textContent).includes(squeeze(text)) === shown;
}, [text, shown]);

async function inspect(page, name) {
  await checkAccessibility(page);
  assert.ok(await page.evaluate(() => [document.documentElement,
    ...document.querySelectorAll('main, .app-topbar, dialog[open], .cw-dialog__body, .cw-dialog__foot')]
    .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'support-' + name + '-' + page.viewportSize().width + '.png'),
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
  assert.equal(await dialog.getByRole('link').count(), 0);
  await inspect(owner, 'setup');
  await start.click();
  const link = dialog.locator('.support-url');
  const code = dialog.locator('.support-pin');
  guestURL = await link.inputValue();
  pin = await code.inputValue();
  assert.equal(await dialog.locator('input[readonly]').count(), 2, 'Only share the session URL and PIN');
  assert.ok(/^\d{6}$/.test(pin), 'Expected a six-digit PIN');
  assert.ok(/^http:\/\/127\.0\.0\.1:\d+\/support\/terminal\/[\w-]+$/.test(guestURL), 'Unexpected guest URL');
  const { origin, pathname } = new URL(guestURL);
  assert.notEqual(origin, base);
  assert.ok(await link.evaluate(input => input.readOnly) && await code.evaluate(input => input.readOnly));

  const guest = await openPage(origin, '/', 'en-US');
  assert.ok(guest.url() === origin + pathname, 'Guest root must stay on the isolated session port');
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
  await guest.locator('#guest-mode[data-control=true]').waitFor();
  await guest.locator('#guest-time').waitFor();

  // The guest sees the owner's terminal and writes there, but every line is asked for.
  const keyboard = guest.locator('.xterm-helper-textarea');
  const write = async line => {
    await keyboard.focus();
    await guest.keyboard.type(line);
    await shows(guest, line);
  };
  const ask = async line => {
    await write(line);
    await guest.keyboard.press('Enter');
    await shows(guest, line, false);
  };
  const lines = page => page.locator('.terminal-screen .xterm-rows');
  await lines(guest).filter({ hasText: /\S/ }).waitFor();
  const guestState = state => guest.locator('.guest-state[data-state=' + state + ']').waitFor();
  const pending = dialog.locator('.support-pending [data-request-id]');
  for (const [line, decision, outcome] of [
    ['echo refused-$((40 + 2))', 'reject', 'rejected'], ['echo approved-$((40 + 2))', 'approve', 'approved'],
  ]) {
    await ask(line);
    await guestState('pending');
    await pending.waitFor();
    assert.equal(await pending.locator('.support-command').innerText(), line);
    assert.equal(await owner.locator('.support-open .support-status__count').textContent(), '1');
    const positions = await pending.locator('button').evaluateAll(buttons => buttons.map(b => b.getBoundingClientRect().top));
    assert.equal(positions[0], positions[1], 'approval buttons should be side by side');
    assert.ok((await code.inputValue()) === pin, 'PIN changed on owner update');
    if (decision === 'reject') await Promise.all([inspect(owner, 'pending'), inspect(guest, 'request')]);
    await pending.locator('.support-' + decision).click();
    await guestState(outcome);
    await pending.waitFor({ state: 'hidden' });
  }
  for (const page of [owner, guest]) {
    await shows(page, 'approved-42');
    assert.ok(!(await lines(page).innerText()).includes('refused-'), 'a rejected command ran');
  }
  await inspect(guest, 'approved');

  await dialog.locator('.cw-dialog__head button').click();
  await dialog.waitFor({ state: 'hidden' });
  // The terminal itself shows what a guest writes and asks for.
  const row = owner.locator('.support-guest__request');
  await write('echo jnXine');
  await owner.locator('.support-typing').filter({ hasText: 'echo jnXine' }).waitFor();
  assert.ok(!(await lines(owner).innerText()).includes('jnXine'), 'an unsent line reached the terminal');
  // The usual editing keys correct it.
  for (const key of ['Home', ...Array(5).fill('ArrowRight'), 'Delete']) await guest.keyboard.press(key);
  await guest.keyboard.type('i');
  await guest.keyboard.press('End');
  for (const _ of 'Xine') await guest.keyboard.press('Backspace');
  await write('line-$((40 + 2))');
  // Output of the owner moves the unsent line along instead of breaking it.
  await owner.locator('.xterm-helper-textarea').focus();
  await owner.keyboard.type('echo owner-$((40 + 2))');
  await owner.keyboard.press('Enter');
  await shows(guest, 'owner-42');
  await shows(guest, 'echo inline-$((40 + 2))');
  await inspect(guest, 'writing');
  await keyboard.focus();
  await guest.keyboard.press('Enter');
  await row.waitFor();
  await inspect(owner, 'request-row');
  await row.locator('button').first().click();
  await guestState('approved');
  await shows(guest, 'inline-42');
  await guest.locator('[data-terminal-key=ctrl_c]').click();
  await row.filter({ hasText: 'Ctrl+C' }).locator('button').first().click();
  await guestState('approved');

  const status = owner.locator('.app-topbar .support-status');
  const badge = status.locator('.support-status__count[data-visible=true]');
  assert.equal(await status.count(), 0);
  await owner.locator('a[href="/system"]:visible').first().click();
  await owner.waitForURL(base + '/system');
  await status.waitFor();
  assert.equal(owners.length, 1, 'Switching menus must retain the owner socket');
  assert.ok(!owners[0].isClosed());
  assert.equal(await owner.locator('.support-url, .support-pin').count(), 0);
  assert.ok(await owner.evaluate(([secret, url, path]) => {
    const stored = JSON.stringify([localStorage, sessionStorage, location.href, history.state]);
    return ![secret, url, path.split('/').at(-1)].some(value => stored.includes(value));
  }, [pin, guestURL, pathname]), 'Sensitive data must not persist in navigation or storage');
  // Several lines may wait at once.
  await ask('uptime');
  await badge.filter({ hasText: '1' }).waitFor();
  await ask('true');
  await badge.filter({ hasText: '2' }).waitFor();
  await inspect(owner, 'indicator');
  await status.press('Enter');
  await pending.nth(1).waitFor();
  await pending.first().filter({ hasText: 'uptime' }).locator('.support-approve').click();
  await pending.filter({ hasText: 'uptime' }).waitFor({ state: 'hidden' });
  assert.ok(await code.inputValue() === pin && await link.inputValue() === guestURL, 'Unexpected session after navigation');
  await owner.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  assert.ok(await status.evaluate(button => document.activeElement === button));

  for (const [locale, theme, width, caption] of [
    ['en', 'dark', 844, 'Support active'], ['zh-Hans', 'light', 320, '支持中'],
  ]) {
    await owner.evaluate(([locale, theme]) => {
      localStorage.setItem('cw-device-locale', locale);
      localStorage.setItem('cw-device-theme-mode', theme);
    }, [locale, theme]);
    await owner.setViewportSize({ width, height: 720 });
    await owner.reload();
    await badge.waitFor();
    assert.ok((await status.getAttribute('aria-label')).includes(caption));
    assert.equal(await owner.locator('html').getAttribute('data-theme'), theme);
    assert.equal(await dialog.count(), 0, 'Reload must not open a dialog');
    await status.click();
    await pending.waitFor();
    assert.ok(await code.inputValue() === pin && await link.inputValue() === guestURL, 'Unexpected session on reconnect');
    await inspect(owner, 'reconnected-' + locale);
    if (locale === 'en') await dialog.locator('.cw-dialog__head button').click();
  }
  assert.equal(owners.length, 3);
  assert.equal(terminals.length, 1, 'Checking support must not attach a terminal');
  await pending.locator('.support-reject').click();
  await guestState('rejected');
  await badge.waitFor({ state: 'hidden' });
  // Nobody is there to approve while every page of the owner is closed.
  await owner.goto('about:blank');
  await guestState('away');
  await owner.goto(base + '/system');
  await status.waitFor();
  await guest.locator('.guest-state[data-state=away]').waitFor({ state: 'hidden' });
  await status.click();
  const last = owners.at(-1);
  const closed = last.waitForEvent('close', { timeout: 6000 });
  await dialog.locator('.support-stop').click();
  await guest.locator('#guest-closed[data-reason=stopped]').waitFor();
  await status.waitFor({ state: 'hidden' });
  await dialog.waitFor({ state: 'hidden' });
  await closed;
  await owner.reload();
  await owner.locator('a[aria-current=page][href="/system"]:visible').first().waitFor();
  assert.equal(await status.count(), 0);
  assert.equal(owners.length, 4, 'No owner connection on ordinary pages after stop');

  // A guest who may do everything types in the terminal itself, with its keys.
  await owner.goto(base + '/terminal');
  await owner.locator('[data-terminal=connected]').waitFor();
  await owner.locator('.support-open button').click();
  await choose(dialog.locator('.support-mode .cw-select'), ownerLabels[await owner.locator('html').getAttribute('lang')].allow_all);
  await inspect(owner, 'allow-all');
  await start.click();
  pin = await code.inputValue();
  const trusted = await openPage(new URL(await link.inputValue()).origin, '/', 'ko-KR');
  await trusted.locator('#guest-pin').fill(pin);
  await trusted.locator('.guest-join').click();
  await trusted.locator('#guest-mode[data-mode=allow_all][data-control=true]').waitFor();
  await dialog.locator('.cw-dialog__head button').click();
  await dialog.waitFor({ state: 'hidden' });
  // Both sides see what the other one writes.
  await owner.locator('.xterm-helper-textarea').focus();
  await owner.keyboard.type(': own');
  await trusted.locator('.support-typing').filter({ hasText: ': own' }).waitFor();
  await inspect(trusted, 'host-writes');
  await owner.keyboard.press('Enter');
  await trusted.locator('.xterm-helper-textarea').focus();
  await trusted.keyboard.type('printf "\\033[c\\033[6n"; echo typed-$((40 + 2))한글');
  await trusted.locator('[data-terminal-key=enter]').click();
  await shows(trusted, 'typed-42한글');
  await trusted.keyboard.type('cat');
  await trusted.keyboard.press('Enter');
  await trusted.locator('[data-terminal-key=ctrl]').click();
  await trusted.keyboard.type('c');
  await shows(trusted, '^C');
  await inspect(trusted, 'trusted');
  // Its end is the end of the session.
  await trusted.locator('.guest-leave').click();
  await trusted.locator('#guest-closed[data-reason=stopped]').waitFor();
  // The next session starts from the same choices, on every device.
  await owner.evaluate(() => sessionStorage.clear());
  await owner.reload();
  await owner.locator('.support-open button').click();
  await start.waitFor();
  assert.equal(await dialog.locator('.support-timeout').count(), 0, 'The last command permission was not kept');

  assert.ok(!logs.some(line => line.includes(pin) || line.includes(wrongPin)), 'PIN in browser log');
  assert.deepEqual(failures, []);
  console.log('Support browser passed: guest root, PIN retry, decisions, menu and reload, stop, mobile and axe');
} catch (error) {
  // Playwright call logs may include fill values, selectors or navigation URLs.
  let message = error.message;
  for (const secret of [pin, wrongPin, guestURL]) if (secret) message = message.replaceAll(secret, '[redacted]');
  throw new Error(message);
} finally {
  await browser.close();
}
