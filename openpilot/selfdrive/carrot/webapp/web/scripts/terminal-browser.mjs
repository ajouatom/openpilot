import assert from 'node:assert/strict';
import { EventEmitter, once } from 'node:events';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { clipboardLabels } from '../apps/web/src/device/terminal/clipboard-labels.ts';
import { commandLabels } from '../apps/web/src/device/terminal/command-labels.ts';
import { labels } from '../apps/web/src/device/terminal/labels.ts';
import { ownerLabels } from '../apps/web/src/device/terminal/owner-labels.ts';
import { checkAccessibility } from './accessibility.mjs';
import { typeComposed } from './ime.mjs';

async function terminalTrial(page, base) {
  const api = base + '/api/v1/terminal/';
  const capabilities = base + '/api/v1/capabilities';
  const data = await (await page.request.get(capabilities)).json();
  const enabled = ['capabilities'];
  const sessions = [];
  const runs = [];
  const commands = ['help', 'web-intro', 'unknown'];
  const failing = page.viewportSize().width === 320;
  let catalogReads = 0;
  let intro = false;
  let reads = 0;
  await page.route('**/*', route => {
    const request = route.request();
    const url = request.url();
    if (url === api + 'commands/run') {
      assert.equal(request.method(), 'POST');
      const body = request.postDataJSON();
      runs.push(body);
      let out = 'carrot help [command]\ncarrot web-intro';
      if (body.command === 'web-intro') {
        out = intro ? '/intro?preview=1' : '//other.invalid/intro?preview=1';
        intro = true;
      }
      return route.fulfill({ json: { ok: true, rc: 0, out, error: '' } });
    }
    assert.equal(request.method(), 'GET');
    if (url === capabilities) return route.fulfill({ json: { ...data, supported_features: enabled } });
    if (url === api + 'status') {
      reads++;
      return route.fulfill({ json: { session: 'login-shell', alive: false, pid: null, primary: false,
        clients: 0, cols: 100, rows: 30, history_bytes: 0 } });
    }
    if (url === api + 'commands') {
      catalogReads++;
      if (catalogReads === 1 && failing) return route.abort();
      return route.fulfill({ json: { ok: true, command: 'carrot',
        commands: commands.map(name => ({ name, usage: 'carrot ' + name, summary: name })) } });
    }
    if (url === base + '/intro?preview=1') return route.fulfill({ contentType: 'text/html', body: '<title>Preview</title>' });
    assert.ok(url === base + '/terminal' || url === base + '/drive' || url === base + '/system/terminal' || url.startsWith(base + '/assets/'), url);
    return route.continue();
  });

  // Never forward a socket to a device, even if the page requests an unexpected URL.
  await page.routeWebSocket('**/*', socket => {
    assert.equal(socket.url(), api.replace('http:', 'ws:') + 'stream');
    const session = { send: frame => socket.send(JSON.stringify(frame)), print: text => socket.send(Buffer.from(text)), input: [], events: new EventEmitter(), ended: false, drop: () => socket.close() };
    const index = sessions.push(session);
    socket.onClose(() => session.events.emit('close'));
    socket.onMessage(async message => {
      if (Buffer.isBuffer(message)) {
        assert.ok(session.size, 'input before attach');
        session.input.push(message);
        return;
      }
      const frame = JSON.parse(message);
      if (session.size && frame.type === 'end') {
        assert.deepEqual(frame, { type: 'end' });
        session.ended = true;
        socket.send(JSON.stringify({ type: 'exit' }));
        await socket.close();
        return;
      }
      const { cols, rows } = frame;
      assert.deepEqual(frame, { type: session.size ? 'resize' : 'attach', cols, rows });
      assert.ok([cols, rows].every(value => Number.isInteger(value) && value > 0));
      if (!session.size) {
        socket.send(JSON.stringify({ type: 'ready', cols, rows, ...(index > 1 && { path: '/data/openpilot' }) }));
        socket.send(Buffer.from('\x1b[32mcarrot-' + index + '\x1b[0m\r\n'));
      } else if (session.size.cols !== cols) {
        session.events.emit('columns', cols);
      }
      session.size = { cols, rows };
    });
  });
  return { enabled, sessions, reads: () => reads, runs, failing, catalogReads: () => catalogReads };
}

/** What the shell holds after these keys. */
const typed = session => {
  let line = '';
  for (const char of Buffer.concat(session.input.splice(0)).toString()) line = char === '\x7f' ? [...line].slice(0, -1).join('') : line + char;
  return line;
};

/** The ways in which keyboard apps and input methods write text. */
async function compose(page, session) {
  const before = session.input.splice(0);
  const cdp = await page.context().newCDPSession(page);
  const reads = async (expected, how) => {
    for (let i = 0; i < 40 && !session.input.length; i++) await page.waitForTimeout(25);
    await page.waitForTimeout(100);
    assert.equal(typed(session), expected, how);
  };
  // Composition events: Android and desktop input methods.
  for (const [steps, text] of [
    [['ㅎ', '하', '한'], '한'], [['ㄱ', '그', '글'], '글'], [['n', 'ni', 'nih', 'nihao'], '你好'], [['k', 'か', 'かn', 'かん'], '漢'], [['t', 'to', 'tô'], 'tối'],
  ]) {
    await typeComposed(cdp, steps, text);
    await reads(text, 'composed ' + text);
  }
  // Delete and insert without a composition: iOS, and Android keyboards without suggestions.
  await page.evaluate(() => {
    for (const step of ['ㅎ', '하', '한', 'ㄱ', '그', '글']) {
      if (step !== 'ㅎ' && step !== 'ㄱ') document.execCommand('delete');
      document.execCommand('insertText', false, step);
    }
  });
  await reads('한글', 'replaced letters');
  // A key that carries the letter itself, as on a Hangul or Cyrillic layout.
  await cdp.send('Input.dispatchKeyEvent', { type: 'keyDown', key: 'ф', code: 'KeyA', text: 'ф', windowsVirtualKeyCode: 65 });
  await cdp.send('Input.dispatchKeyEvent', { type: 'keyUp', key: 'ф', code: 'KeyA', windowsVirtualKeyCode: 65 });
  await reads('ф', 'a letter key');
  await page.keyboard.press('Backspace');
  await page.keyboard.press('Enter');
  for (let i = 0; i < 40 && Buffer.concat(session.input).length < 2; i++) await page.waitForTimeout(25);
  assert.equal(Buffer.concat(session.input.splice(0)).toString(), '\x7f\r');
  await cdp.detach();
  session.input.push(...before);
}

export async function checkTerminal(parent, base, theme, locale) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  // Keep the WebSocket mock local to this tab.
  const page = await parent.context().newPage();
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  page.setDefaultTimeout(8000);
  const width = page.viewportSize().width;
  const lang = locale === 'zh-CN' ? 'zh-Hans' : locale.split('-')[0];
  const t = labels[lang];
  const state = value => page.locator('[data-terminal="' + value + '"]').waitFor();
  const key = name => page.locator('[data-terminal-key="' + name + '"]');
  const connected = async index => {
    await state('connected');
    await page.locator('.terminal-screen .xterm-rows').filter({ hasText: 'carrot-' + index }).waitFor();
  };
  const inspect = async name => {
    await checkAccessibility(page);
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.system-terminal-shell, .terminal-screen, dialog[open] .cw-dialog__body, dialog[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'terminal ' + name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'terminal-' + name + '-' + width + '.png'), animations: 'disabled',
    });
  };
  try {
    await page.addInitScript(() => {
      window.addEventListener('securitypolicyviolation', event => { throw Error(event.violatedDirective); });
    });
    await page.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });
    const { enabled, sessions, reads, runs, failing, catalogReads } = await terminalTrial(page, base);
    await page.route(base + '/api/v1/capabilities', route => route.abort(), { times: 1 });
    await page.goto(base + '/terminal');
    await page.locator('.device-connection[data-state=offline]').waitFor();
    assert.equal(await page.locator('.terminal-unavailable a').count(), 0);
    await page.locator('.device-connection button').click();
    await state('unsupported');
    assert.equal(await page.locator('[data-terminal=unsupported] :is(a, button, input)').count(), 0);
    await inspect('unsupported');
    assert.equal(reads(), 0);
    assert.equal(sessions.length, 0);

    enabled.push('terminal_status', 'terminal_stream', 'terminal_commands', 'run_terminal_command');
    await page.goto(base + '/system/terminal');
    await page.waitForURL(base + '/terminal');
    await connected(1);
    assert.equal(await page.locator('html').getAttribute('lang'), lang);
    assert.equal(await page.locator('html').getAttribute('data-theme'), theme);
    const input = page.locator('.terminal-screen .xterm-helper-textarea');
    assert.equal(await input.getAttribute('aria-label'), t.input);
    await inspect('connected');
    // The letters are as large as in the previous web, at each screen width.
    const letters = () => page.locator('.terminal-screen .xterm-rows').evaluate(el => getComputedStyle(el).fontSize);
    assert.equal(await letters(), width <= 380 ? '11px' : width <= 640 ? '12px' : '13px');
    if (width === 320) {
      // A finger moves the history without focusing the terminal, so no keyboard opens.
      const lines = page.locator('.terminal-screen .xterm-rows');
      sessions[0].print(Array.from({ length: 200 }, (_, i) => 'line-' + i + '.').join('\r\n'));
      await lines.filter({ hasText: 'line-199.' }).waitFor();
      const box = await page.locator('.terminal-screen').boundingBox();
      const touch = await page.context().newCDPSession(page);
      const swipe = async (from, to) => {
        const at = y => [{ x: box.x + box.width / 2, y: box.y + box.height * y }];
        await touch.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: at(from) });
        for (let i = 1; i <= 8; i++) {
          await touch.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: at(from + (to - from) * i / 8) });
        }
        await touch.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
      };
      await swipe(0.1, 0.9);
      await lines.filter({ hasNotText: 'line-199.' }).waitFor();
      assert.ok(!await input.evaluate(el => el === document.activeElement), 'scrolling opened the keyboard');
      await inspect('scrolled');
      for (let i = 0; i < 40 && !(await lines.innerText()).includes('line-199.'); i++) await swipe(0.9, 0.1);
      await lines.filter({ hasText: 'line-199.' }).waitFor();
      assert.equal(sessions[0].input.length, 0, 'scrolling the history typed something');
      sessions[0].print('\x1bccarrot-1\r\n');
      await connected(1);
    }
    const c = commandLabels[lang];
    // Support holds the session actions that the bar leaves out.
    const words = ownerLabels[lang];
    const trigger = page.locator('.system-terminal__bar .support-open button');
    const support = page.getByRole('dialog', { name: words.title, exact: true });
    const inside = name => support.getByRole('button', { name, exact: true });
    const choose = async name => {
      await trigger.press('Enter');
      await inside(name).press('Enter');
    };
    const leave = async () => {
      await page.keyboard.press('Escape');
      await support.waitFor({ state: 'hidden' });
      await trigger.and(page.locator(':focus')).waitFor();
    };
    const toast = text => page.locator('.cw-toast[data-open=true]').filter({ hasText: text }).waitFor();
    const path = page.locator('.system-terminal__path');
    assert.equal(await path.count(), 0, 'an unreadable folder is not shown');
    sessions[0].send({ type: 'path', path: '/data/openpilot' });
    await path.filter({ hasText: '/data/openpilot' }).waitFor();
    sessions[0].send({ type: 'path', path: '/data/openpilot/' + 'long-folder/'.repeat(12) });
    await path.filter({ hasText: 'long-folder' }).waitFor();
    await inspect('long-path');
    const panel = page.getByRole('dialog', { name: c.title, exact: true });
    const choices = panel.getByRole('combobox', { name: c.choose });
    const run = panel.getByRole('button', { name: c.run, exact: true });
    const pickIntro = async () => {
      await choices.click();
      await choices.press('Home');
      await choices.press('ArrowDown');
      await choices.press('Enter');
      await panel.locator('code').filter({ hasText: 'carrot web-intro' }).waitFor();
    };
    assert.equal(catalogReads(), 0);
    await choose(c.title);
    if (failing) await panel.getByRole('button', { name: c.retry }).click();
    await run.click();
    await panel.locator('pre').filter({ hasText: 'carrot help [command]' }).waitFor();
    assert.deepEqual(runs.at(-1), { command: 'help', args: [] });
    await inspect('commands');
    await choices.click();
    await panel.getByRole('option', { name: c.help }).waitFor();
    assert.equal(await panel.getByRole('option').count(), 2);
    await choices.press('Escape');
    await pickIntro();
    await run.click();
    await panel.getByText(c.failed, { exact: true }).waitFor();
    assert.equal(page.url(), base + '/terminal');
    await page.keyboard.press('Escape');
    await panel.waitFor({ state: 'hidden' });
    await inside(c.title).and(page.locator(':focus')).waitFor();
    await support.getByText(words.unsupported).waitFor();
    assert.equal(await support.locator('.support-start').count(), 0, 'no session can start without support');
    await inspect('support');
    await leave();
    await connected(1);
    assert.equal(sessions.length, 1);
    assert.equal(sessions[0].input.length, 0);

    // The arrows, copy and paste are in view at any width, without scrolling the row.
    const edge = await page.locator('.system-terminal__keys').evaluate(el => el.getBoundingClientRect().right);
    for (const name of ['copy', 'paste', 'left', 'up', 'down', 'right', 'enter']) {
      const box = await key(name).boundingBox();
      assert.ok(box && box.x >= 0 && box.x + box.width <= edge, name + ' is out of view');
    }
    const clip = clipboardLabels[lang];
    await key('copy').click();
    const copying = page.getByRole('dialog', { name: clip.copyTitle, exact: true });
    assert.ok((await copying.locator('textarea').inputValue()).includes('carrot-1'));
    await inspect('copy');
    await copying.getByRole('button', { name: clip.copyAll, exact: true }).click();
    await toast(clip.copied);
    await copying.waitFor({ state: 'hidden' });
    const pasting = page.getByRole('dialog', { name: clip.pasteTitle, exact: true });
    const sent = async expected => {
      for (let i = 0; i < 40 && Buffer.concat(sessions.at(-1).input).length < Buffer.byteLength(expected); i++) await page.waitForTimeout(25);
      assert.equal(Buffer.concat(sessions.at(-1).input.splice(0)).toString(), expected);
    };
    // What was copied can be pasted. Then two lines run as one entry of a shell that asks for it.
    await key('paste').click();
    await pasting.locator('textarea').press('Control+V');
    assert.ok((await pasting.locator('textarea').inputValue()).includes('carrot-1'));
    sessions[0].print('\x1b[?2004h');
    await pasting.locator('textarea').fill('echo 한글\npwd\n');
    await inspect('paste');
    await pasting.getByRole('button', { name: clip.run, exact: true }).click();
    await sent('\x1b[200~echo 한글\rpwd\x1b[201~\r');
    sessions[0].print('\x1b[?2004l');
    await key('up').click();
    await sent('\x1b[A');

    const sheets = () => page.evaluate(() => document.adoptedStyleSheets.length);
    const beforeReconnect = await sheets();
    const first = sessions[0];
    const next = event => once(first.events, event, { signal: AbortSignal.timeout(8000) });
    if (width === 1280) {
      const before = first.size.cols;
      const resized = next('columns');
      await page.setViewportSize({ width: 640, height: 800 });
      assert.ok((await resized)[0] < before);
      assert.equal(await letters(), '12px');
      await page.setViewportSize(parent.viewportSize());
    }
    await input.focus();
    await page.keyboard.press('Control+k');
    await page.keyboard.insertText('한글');
    await page.keyboard.type('ok');
    await page.keyboard.press('Enter');
    await compose(page, first);
    await key('ctrl_c').click();
    await toast(t.interrupted);
    const closed = next('close');
    await key('detach').click();
    await state('detached');
    await closed;
    assert.equal(Buffer.concat(first.input).toString(), '\x0b한글ok\r\x03');
    assert.equal(first.ended, false, 'detach must leave the session alive');
    const reconnect = page.locator('.terminal-reconnect');
    await reconnect.and(page.locator(':focus')).click();
    await connected(2);
    await toast(t.reconnected);
    await input.and(page.locator(':focus')).waitFor();
    assert.equal(await sheets(), beforeReconnect, 'retained terminal styles after reconnect');
    await path.filter({ hasText: '/data/openpilot' }).waitFor();
    // Another page and back shows the same terminal on the same connection.
    await page.locator('.terminal-screen .xterm-rows').evaluate(el => { el.dataset.kept = 'yes'; });
    const menu = href => page.locator('nav a[href="' + href + '"]:visible').click();
    await menu('/drive');
    await page.locator('.terminal-page').waitFor({ state: 'hidden' });
    await menu('/terminal');
    await connected(2);
    assert.equal(await page.locator('.terminal-screen .xterm-rows').getAttribute('data-kept'), 'yes');
    assert.equal(sessions.length, 2);
    // A lost connection returns by itself, with the history in place of the old text.
    await sessions[1].drop();
    await page.locator('.terminal-screen .xterm-rows').filter({ hasText: 'carrot-3' }).waitFor();
    assert.ok(!(await page.locator('.terminal-screen .xterm-rows').innerText()).includes('carrot-2'));
    await state('connected');
    assert.equal(sessions.length, 3);
    // Detached by the user, it stays away until the user asks.
    await key('detach').click();
    await state('detached');
    await menu('/drive');
    await menu('/terminal');
    await page.evaluate(() => window.dispatchEvent(new Event('online')));
    await page.waitForTimeout(300);
    await state('detached');
    assert.equal(sessions.length, 3);
    await reconnect.click();
    await connected(4);
    const last = sessions[3];
    await path.filter({ hasText: '/data/openpilot' }).waitFor();
    await choose(t.end);
    const dialog = page.getByRole('dialog', { name: t.end, exact: true });
    await dialog.waitFor();
    await inspect('confirm');
    await dialog.getByRole('button', { name: t.cancel, exact: true }).click();
    await dialog.waitFor({ state: 'hidden' });
    await state('connected');
    assert.equal(last.ended, false);
    await inside(t.end).press('Enter');
    await dialog.locator('.cw-btn--danger').click();
    await state('exited');
    await dialog.waitFor({ state: 'hidden' });
    assert.equal(await inside(t.end).count(), 0);
    await inside(t.reconnect).waitFor();
    await leave();
    assert.equal(last.ended, true);
    assert.equal(sessions.length, 4, 'an ended session started again');
    assert.equal(await path.count(), 0);
    await choose(c.title);
    await pickIntro();
    await run.click();
    await page.waitForURL(base + '/intro?preview=1');
    assert.deepEqual(runs.at(-1), { command: 'web-intro', args: [] });
    assert.deepEqual(errors, []);
  } finally {
    await page.close();
  }
}
