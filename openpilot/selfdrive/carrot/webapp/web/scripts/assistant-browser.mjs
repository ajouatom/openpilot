import assert from 'node:assert/strict';
import { randomBytes } from 'node:crypto';
import { isDeepStrictEqual } from 'node:util';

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
  const toolsKey = 'carrot-assistant-tools-v1';
  const tools = randomBytes(32).toString('base64url');
  const calls = [];
  let browser_token, account_code, expires_at;
  let creates = 0, disconnects = 0;
  let status = 'pending';
  const respond = async route => {
    const request = route.request();
    assert.equal(request.method(), 'POST');
    const body = request.postDataJSON();
    const action = body.action;
    assert.ok(['create', 'code', 'inspect', 'disconnect'].includes(action));
    const expected = action === 'create' ? { action } : { action, browser_token };
    if (action === 'disconnect') expected.credentials = { tools };
    // A failed assertion must never print the credentials or the response.
    assert.ok(isDeepStrictEqual(body, expected), 'unexpected assistant request fields');
    calls.push(action);
    switch (action) {
      case 'create':
        if (++creates === 1) return route.fulfill({ status: 503 });
        browser_token = randomBytes(32).toString('base64url');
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
  const click = name => panel.locator('button.assistant-' + name).click();
  const code = panel.locator('#assistant-code');
  const peer = panel.locator('#assistant-peer');
  const dialog = page.getByRole('dialog');
  const inspect = async () => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.assistant-connection, dialog[open] .cw-dialog__body, dialog[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'assistant horizontal overflow');
  };
  const noSession = () => page.evaluate(key => localStorage.getItem(key) === null && sessionStorage.getItem(key) === null, sessionKey);

  await page.route(capabilities, features);
  await page.route(api, respond);
  try {
    await page.goto(base + '/system/diagnostics');
    await page.locator('main a[href="/system/diagnostics/assistant"]').click();
    await state('unsupported');
    assert.equal(await panel.locator('button.assistant-code:enabled').count(), 0);
    assert.deepEqual(calls, []);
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

    await page.evaluate(([key, value]) => localStorage.setItem(key, value), [toolsKey, tools]);
    status = 'linked';
    calls.length = 0;
    await page.reload();
    await state('linked');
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
    status = 'screen';
    await click('inspect');
    await state('screen');
    await click('disconnect');
    await dialog.waitFor();
    await inspect();
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    assert.ok(!calls.includes('disconnect'), 'cancel must not disconnect');
    assert.ok(await page.evaluate(([key, value]) => localStorage.getItem(key) === value, [toolsKey, tools]));
    await click('disconnect');
    await dialog.locator('button.assistant-confirm-disconnect').click();
    await state('unknown');
    await panel.getByRole('alert').waitFor();
    assert.ok(!await noSession());
    assert.ok(await page.evaluate(([key, value]) => localStorage.getItem(key) === value, [toolsKey, tools]));
    await click('inspect');
    await state('screen');
    await click('disconnect');
    await dialog.locator('button.assistant-confirm-disconnect').click();
    await state('disconnected');
    assert.equal(disconnects, 2);
    assert.ok(await noSession());
    assert.ok(await page.evaluate(key => localStorage.getItem(key) === null, toolsKey));
  } finally {
    await page.unroute(api, respond);
    await page.unroute(capabilities, features);
  }
}
