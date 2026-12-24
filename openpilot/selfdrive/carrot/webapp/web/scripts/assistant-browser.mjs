import assert from 'node:assert/strict';
import { randomBytes } from 'node:crypto';
import { isDeepStrictEqual } from 'node:util';

const roles = ['settings', 'tools', 'drive'];
const roleKey = role => 'carrot-assistant-' + role + '-v1';
const newToken = () => randomBytes(32).toString('base64url');

export async function checkAssistant(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/assistant/connection';
  const enabled = ['capabilities'];
  const features = async route => {
    const data = await (await route.fetch()).json();
    return route.fulfill({ json: { ...data, supported_features: enabled } });
  };

  const sessionKey = 'carrot.assistant.session.v1';
  const stale = newToken();
  const credentials = { tools: stale };
  const stored = () => page.evaluate(entries => entries.every(([key, token]) => localStorage.getItem(key) === token),
    roles.map(role => [roleKey(role), credentials[role] ?? null]));
  const permissionsApi = base + '/api/v1/assistant/{settings,tools,drive}';
  const permissions = [];
  let unavailable = true, blocked = true;
  let executed, executions = 0;
  const until = async check => {
    for (let i = 0; i < 200 && !check(); i++) await page.waitForTimeout(50);
    assert.ok(check(), 'timed out');
  };
  const permissionReply = async route => {
    const request = route.request();
    const role = new URL(request.url()).pathname.split('/').pop();
    assert.equal(request.method(), 'POST');
    assert.ok(enabled.includes('assistant_' + role));
    const body = request.postDataJSON();
    const { action } = body;
    const token = credentials[role];
    if (action === 'execute') {
      executions++;
      assert.ok(body.token === token);
      return route.fulfill({ json: executed });
    }
    assert.ok(action === 'enable' || (token && ['inspect', 'disable'].includes(action)));
    const expected = action === 'enable' ? { action, confirmed: true } : { action, token };
    assert.ok(isDeepStrictEqual(body, expected), 'unexpected permission request fields');
    permissions.push(role + '.' + action);
    if (action === 'enable') {
      if (blocked) return route.fulfill({ status: 409 });
      credentials[role] = newToken();
      return route.fulfill({ json: { status: 'granted', token: credentials[role] } });
    }
    if (action === 'inspect' && unavailable) return route.fulfill({ status: 503 });
    // The host revokes local grants before contacting the relay, even if the relay fails.
    if (action === 'disable' || token === stale || disconnects > 0) delete credentials[role];
    return route.fulfill({ json: { status: credentials[role] ? 'enabled' : 'disabled' } });
  };
  const calls = [];
  let waiting = {};
  const acknowledged = [];
  let browser_token, account_code, expires_at;
  let creates = 0, disconnects = 0;
  let status = 'pending';
  const respond = async route => {
    const request = route.request();
    assert.equal(request.method(), 'POST');
    const body = request.postDataJSON();
    const action = body.action;
    if (action === 'poll') {
      assert.ok(isDeepStrictEqual(body, { action, browser_token }), 'unexpected poll fields');
      return route.fulfill({ json: status === 'expired' ? { status } : { status: 'commands', drive_refused: false, ...waiting } });
    }
    if (action === 'acknowledge') {
      assert.ok(body.browser_token === browser_token);
      acknowledged.push({ id: body.id, receipt: body.receipt });
      waiting = {};
      return route.fulfill({ json: { status: 'acknowledged' } });
    }
    assert.ok(['create', 'code', 'inspect', 'disconnect'].includes(action));
    const expected = action === 'create' ? { action } : { action, browser_token };
    if (action === 'disconnect' && Object.keys(credentials).length) expected.credentials = credentials;
    // A failed assertion must never print the credentials or the response.
    assert.ok(isDeepStrictEqual(body, expected), 'unexpected assistant request fields');
    calls.push(action);
    switch (action) {
      case 'create':
        if (++creates === 1) return route.fulfill({ status: 503 });
        browser_token = newToken();
        expires_at = Date.now() + 120_000;
        return route.fulfill({ json: { status: 'created', browser_token, expires_at } });
      case 'code':
        account_code = randomBytes(10).toString('hex').toUpperCase();
        return route.fulfill({ json: { status: 'code', account_code, expires_at } });
      case 'inspect':
        if (status === 'expired') return route.fulfill({ json: { status } });
        if (status === 'pending') return route.fulfill({ json: { status, label: 'Waiting peer', expires_at } });
        return route.fulfill({ json: { status, label: 'Verified peer' } });
      case 'disconnect':
        if (++disconnects === 1) return route.fulfill({ status: 503 });
        return route.fulfill({ json: { status: 'disconnected' } });
    }
  };

  const panel = page.locator('.assistant-connection');
  const state = name => page.locator('.assistant-connection[data-state="' + name + '"]').waitFor();
  const details = panel.locator('details.assistant-details');
  const diagnose = async () => {
    if (!await details.evaluate(node => node.open)) await details.locator('summary').click();
  };
  const click = async name => {
    if (name === 'inspect') await diagnose();
    await panel.locator('button.assistant-' + name).click();
  };
  const code = panel.locator('#assistant-code');
  const peer = panel.locator('#assistant-peer');
  const dialog = page.getByRole('dialog');
  const inspect = async () => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.assistant-connection, [data-permission], dialog[open] .cw-dialog__body, dialog[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'assistant horizontal overflow');
  };
  const noSession = () => page.evaluate(key => localStorage.getItem(key) === null && sessionStorage.getItem(key) === null, sessionKey);

  await page.route(capabilities, features);
  await page.route(api, respond);
  await page.route(permissionsApi, permissionReply);
  try {
    await page.goto(base + '/system/diagnostics');
    await page.locator('main a[href="/system/diagnostics/assistant"]').click();
    await state('unsupported');
    assert.equal(await panel.locator('button.assistant-code:enabled').count(), 0);
    assert.deepEqual(calls, []);
    if (page.viewportSize().width === 320) {
      enabled.push('assistant_settings');
      await page.reload();
      await state('unsupported');
      await page.locator('[data-permission="settings"][data-state="disabled"]').waitFor();
      assert.equal(await page.locator('[data-permission]').count(), 1);
      enabled.pop();
    }
    enabled.push('assistant_connection');
    await page.reload();
    await state('idle');
    assert.deepEqual(calls, [], 'opening the page must not create a session');
    await click('code');
    await panel.getByRole('alert').waitFor();
    assert.deepEqual(calls, ['create']);
    await click('code');
    await state('pending');
    await code.waitFor();
    await click('inspect');
    await peer.filter({ hasText: 'Waiting peer' }).waitFor();
    assert.deepEqual(calls.slice(0, 4), ['create', 'create', 'code', 'inspect']);
    assert.ok(await code.inputValue() === account_code);
    await page.evaluate(expected => {
      Object.defineProperty(navigator, 'clipboard', { value: {
        async writeText(value) { window.assistantCopied = value === expected; },
      } });
      document.execCommand = command => {
        if (command !== 'copy') return false;
        const input = document.activeElement;
        window.assistantCopied = input.value.slice(input.selectionStart, input.selectionEnd) === expected;
        return true;
      };
    }, account_code);
    await click('copy');
    await page.waitForFunction(() => window.assistantCopied);
    assert.ok(await page.evaluate(([token, value]) => {
      const navigation = JSON.stringify([location.href, history.state, sessionStorage]);
      return !navigation.includes(token) && !navigation.includes(value)
        && !JSON.stringify(localStorage).includes(value) && !document.body.innerText.includes(token);
    }, [browser_token, account_code]), 'assistant credential exposed');
    await inspect();

    if (page.viewportSize().width === 320) {
      // Let a foreground poll discover expiry without racing a countdown.
      status = 'expired';
      await state('expired');
      await code.waitFor({ state: 'hidden' });
      assert.ok(await noSession());
      status = 'pending';
      calls.length = 0;
      await click('code');
      await state('pending');
      await code.waitFor();
      assert.deepEqual(calls.slice(0, 2), ['create', 'code']);
    }

    await page.evaluate(([key, value]) => localStorage.setItem(key, value), [roleKey('tools'), stale]);
    status = 'linked';
    calls.length = 0;
    await page.reload();
    await state('linked');
    await diagnose();
    await peer.filter({ hasText: 'Verified peer' }).waitFor();
    await code.waitFor({ state: 'hidden' });
    assert.ok(calls.length && calls.every(action => action === 'inspect'), 'restore must only inspect');

    // A late code reply must not expose the spent code or replace the verified link.
    expires_at = Date.now() - 1000;
    await click('code');
    await panel.locator('.assistant-code-expired').waitFor();
    await state('linked');
    await code.waitFor({ state: 'hidden' });
    assert.deepEqual(calls.filter(action => action !== 'inspect'), ['code']);
    assert.equal(await page.locator('[data-permission]').count(), 0);
    assert.deepEqual(permissions, []);

    const row = role => page.locator('[data-permission="' + role + '"]');
    const toggle = role => row(role).getByRole('switch');
    const permissionState = async (role, value) => {
      await page.locator('[data-permission="' + role + '"][data-state="' + value + '"]').waitFor();
      assert.equal(await toggle(role).isDisabled(), value === 'unknown');
      assert.equal(await toggle(role).getAttribute('aria-checked'), String(value === 'enabled'));
    };
    enabled.push(...roles.map(role => 'assistant_' + role));
    await page.reload();
    await state('linked');
    await permissionState('tools', 'unknown');
    await row('tools').getByRole('alert').waitFor();
    assert.ok(await stored(), 'an unavailable service must retain the stored grant');
    unavailable = false;
    await row('tools').locator('.assistant-permission-retry').click();
    await permissionState('tools', 'disabled');
    assert.ok(await stored(), 'a stale grant must be cleared after inspection');
    await toggle('drive').click();
    await dialog.waitFor();
    await inspect();
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    assert.deepEqual(permissions, ['tools.inspect', 'tools.inspect']);
    permissions.length = 0;
    const grant = async role => {
      await toggle(role).click();
      await dialog.locator('.assistant-confirm-enable').click();
    };
    await grant('drive');
    await row('drive').getByRole('alert').waitFor();
    await permissionState('drive', 'disabled');
    assert.ok(await stored());
    blocked = false;
    for (const role of roles) {
      await grant(role);
      await permissionState(role, 'enabled');
    }
    assert.deepEqual(permissions, ['drive.enable', ...roles.map(role => role + '.enable')]);
    assert.ok(await stored());
    permissions.length = 0;
    await page.reload();
    await state('linked');
    for (const role of roles) await permissionState(role, 'enabled');
    assert.deepEqual(permissions.sort(), roles.map(role => role + '.inspect').sort());
    assert.ok(await page.evaluate(tokens => {
      const visible = JSON.stringify([location.href, history.state, sessionStorage, document.body.innerText]);
      return tokens.every(token => !visible.includes(token));
    }, Object.values(credentials)), 'assistant grant exposed');
    await inspect();

    // Requests waiting at the relay run once, from any page, and driving is only mentioned.
    const command = (id, fields) => ({ id: id.repeat(43), expires_at: Date.now() + 25_000, ...fields });
    const last = page.locator('#assistant-last');
    waiting = { drive_refused: true };
    await last.waitFor();
    assert.deepEqual(acknowledged, []);
    executed = { status: 'blocked', reason: 'no_proposal' };
    waiting = { settings: command('a', { operation: 'commit', proposal_id: 'p'.repeat(43) }) };
    await until(() => acknowledged.length === 1);
    assert.deepEqual(acknowledged[0].receipt, { channel: 'settings', outcome: { status: 'blocked', reason: 'no_proposal' } });
    executed = { status: 'result', result: { status: 'needs_input', action: 'bluetooth' } };
    waiting = { tools: command('b', { operation: 'open', action: 'bluetooth' }) };
    await page.waitForURL(base + '/system/diagnostics/bluetooth');
    await until(() => acknowledged.length === 2);
    assert.deepEqual(acknowledged[1].receipt,
      { channel: 'tools', outcome: { status: 'result', result: { status: 'opened', action: 'bluetooth' } } });
    // Never take the page away from someone who is typing.
    await page.locator('.app-search').click();
    await dialog.waitFor();
    waiting = { tools: command('c', { operation: 'open', action: 'assistant' }) };
    await page.waitForResponse(reply => reply.request().postDataJSON()?.action === 'poll');
    await page.waitForResponse(reply => reply.request().postDataJSON()?.action === 'poll');
    assert.equal(acknowledged.length, 2);
    executed = { status: 'result', result: { status: 'needs_input', action: 'assistant' } };
    await page.keyboard.press('Escape');
    await page.waitForURL(base + '/system/diagnostics/assistant');
    await state('linked');
    await until(() => acknowledged.length === 3);
    for (const role of roles) await permissionState(role, 'enabled');
    assert.equal(executions, 3);

    await toggle('settings').click();
    await permissionState('settings', 'disabled');
    assert.equal(permissions.at(-1), 'settings.disable');
    assert.ok(await stored());
    permissions.length = 0;
    const other = await page.context().newPage();
    try {
      await other.route('**/*', route => route.fulfill({ contentType: 'text/html', body: '<!doctype html>' }));
      await other.goto(base);
      credentials.settings = newToken();
      await other.evaluate(([key, value]) => localStorage.setItem(key, value), [roleKey('settings'), credentials.settings]);
    } finally {
      await other.close();
    }
    await permissionState('settings', 'enabled');
    assert.ok(permissions.includes('settings.inspect'), 'a grant from another tab must be verified');

    status = 'screen';
    await click('inspect');
    await state('screen');
    await click('disconnect');
    await dialog.waitFor();
    await inspect();
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    assert.ok(!calls.includes('disconnect'), 'cancel must not disconnect');
    assert.ok(await stored());
    if (page.viewportSize().width === 409) {
      await page.evaluate(key => {
        const get = Storage.prototype.getItem;
        Storage.prototype.getItem = function (name) {
          if (name === key) {
            Storage.prototype.getItem = get;
            throw new DOMException('Blocked', 'SecurityError');
          }
          return get.call(this, name);
        };
      }, roleKey('settings'));
      await click('disconnect');
      await page.locator('dialog.assistant-confirm-disconnect .cw-btn--danger').click();
      await panel.getByRole('alert').waitFor();
      assert.equal(disconnects, 0, 'cannot claim a disconnect when a local grant is unreadable');
      assert.ok(await stored());
    }
    await click('disconnect');
    await page.locator('dialog.assistant-confirm-disconnect .cw-btn--danger').click();
    await state('unknown');
    await panel.getByRole('alert').waitFor();
    assert.ok(!await noSession());
    for (const role of roles) await permissionState(role, 'disabled');
    assert.ok(await stored(), 'revoked permissions must be cleared before retry');
    await click('inspect');
    await state('screen');
    await click('disconnect');
    await page.locator('dialog.assistant-confirm-disconnect .cw-btn--danger').click();
    await state('disconnected');
    assert.equal(disconnects, 2);
    assert.ok(await noSession());
    assert.ok(await page.evaluate(keys => keys.every(key => localStorage.getItem(key) === null), roles.map(roleKey)));
    for (const role of roles) await permissionState(role, 'disabled');
  } finally {
    await page.unroute(permissionsApi, permissionReply);
    await page.unroute(api, respond);
    await page.unroute(capabilities, features);
  }
}
