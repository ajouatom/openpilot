// The installed web's assistant in this web's pages. The relay and the installed server are stand-ins here.
import assert from 'node:assert/strict';
import { randomBytes } from 'node:crypto';

const roles = ['settings', 'drive', 'tools'];
const id = () => randomBytes(32).toString('base64url');

export async function checkAssistant(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const relayUrl = 'https://carrot-mcp.shind0.synology.me/bridge/*';
  const deviceUrl = base + '/api/assistant/*/*';
  const name = 'ShowCustomBrightness';
  const grants = {}, seen = [], executed = [], acknowledged = [];
  const browser_token = id();
  let waiting = {}, linked = false;

  const relay = async route => {
    const request = route.request();
    const operation = new URL(request.url()).pathname.split('/').pop();
    const body = request.postDataJSON();
    const local = Object.values(grants);
    assert.ok(!local.some(token => JSON.stringify([body, request.headers()]).includes(token)), 'a device permission left the device');
    if (operation !== 'create') assert.ok(request.headers().authorization === 'Bearer ' + browser_token);
    let json = {};
    if (operation === 'create') json = { browser_token, expires_at: Date.now() + 300_000 };
    if (operation === 'account_code') json = { account_code: 'A'.repeat(20) };
    if (operation.startsWith('poll')) json = { connected: linked, account_linked: linked, expires_at: linked ? null : Date.now() + 300_000, ...waiting };
    if (operation.endsWith('ack')) {
      acknowledged.push({ operation, ...body });
      waiting = {};
    }
    if (operation === 'disconnect') seen.push('disconnect');
    await route.fulfill({ json, headers: { 'Access-Control-Allow-Origin': base } });
  };
  const device = async route => {
    const [role, operation] = new URL(route.request().url()).pathname.split('/').slice(-2);
    const token = route.request().headers().authorization?.slice('Bearer '.length);
    if (operation === 'enable') {
      grants[role] = id();
      return route.fulfill({ json: { ok: true, token: grants[role] } });
    }
    assert.ok(token === grants[role], role);
    if (operation === 'disable') {
      delete grants[role];
      return route.fulfill({ json: { ok: true, revoked: true } });
    }
    const { command } = route.request().postDataJSON();
    executed.push([role, command.operation, command.action ?? command.name]);
    const reply = role === 'drive' ? { id: command.id, status: 'completed', direction: 'left' }
      : role === 'tools' ? { status: 'open_requested', action: command.action }
        : command.operation === 'prepare' ? { status: 'prepared', name: command.name, proposed: command.value, proposal_id: id() }
          : { status: 'applied', name, current: 55 };
    return route.fulfill({ json: { ok: true, ...reply } });
  };
  const command = fields => ({ id: id(), expires_at: Date.now() + 20_000, ...fields });
  async function ask(channel, fields) {
    const count = acknowledged.length;
    waiting = { [channel]: command(fields) };
    for (let i = 0; i < 200 && acknowledged.length === count; i++) await page.waitForTimeout(50);
    assert.equal(acknowledged.length, count + 1, channel);
    return acknowledged.at(-1);
  }

  await page.route(relayUrl, relay);
  await page.route(deviceUrl, device);
  try {
    await page.goto(base + '/system/diagnostics/assistant');
    const panel = page.locator('#assistantPanel');
    const permissions = panel.locator(':scope > section');
    const status = panel.locator('#assistantStatus');
    await panel.waitFor();
    await checkAccessibility();
    const off = await permissions.getByRole('button').allTextContents();
    for (const i of roles.keys()) await permissions.nth(i).getByRole('button').click();
    await page.waitForFunction(() => ['settings', 'drive', 'tools'].every(role => localStorage.getItem('carrot-assistant-' + role + '-v1')));
    await panel.locator('#assistantAccountPair').click();
    await page.waitForFunction(() => document.getElementById('assistantAccountCode').value.length === 20);
    await checkAccessibility();
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), 'assistant horizontal overflow');
    const before = await status.textContent();
    linked = true;
    await page.waitForFunction(text => document.getElementById('assistantStatus').textContent !== text, before);

    const row = page.locator(`[data-setting="${name}"]`).first();
    const applied = await ask('settings_command', { operation: 'commit', proposal_id: id() });
    assert.deepEqual(applied.result, { status: 'applied', name, current: 55 });
    await row.waitFor();
    assert.equal((await ask('tools_command', { operation: 'open', action: 'bluetooth' })).result.status, 'opened');
    await page.waitForURL(base + '/system/diagnostics/bluetooth');
    assert.equal((await ask('drive_command', { operation: 'execute', action: 'lane_left', expires_at: Date.now() + 4900 })).result.status, 'completed');
    assert.equal((await ask('command', { status: 'queued', name })).status, 'opened');
    await row.waitFor();
    assert.equal((await ask('command', { status: 'queued', name: 'NoSuchSetting' })).status, 'unavailable');

    // The Android app calls these methods and reads the result until it is there.
    const call = async (method, args, key = id()) => {
      assert.ok(await page.evaluate(([method, args, key]) =>
        window.CarrotLocalVoice[method](...args, key, Date.now() + 4900), [method, args, key]), method);
      return (await page.waitForFunction(key => window.CarrotLocalVoice.result(key), key)).jsonValue();
    };
    const search = id();
    const found = await call('findSettings', [name], search);
    const links = page.locator('dialog.command-palette[open] .palette-item');
    assert.deepEqual([found.status, found.total], ['found', await links.count()]);
    assert.ok((await links.first().getAttribute('href')).endsWith('item=' + name));
    assert.equal((await call('setResultValue', [search, 1, 55, 'en'])).status, 'applied');
    await page.keyboard.press('Escape');
    await links.first().waitFor({ state: 'hidden' });
    assert.equal((await call('setResultValue', [search, 1, 55, 'en'])).status, 'no_result');
    assert.equal((await call('setValue', [name, 99999])).status, 'range');
    assert.equal(await call('start', ['lane_left']), 'completed');
    assert.equal(await call('start', ['lane_left']), 'duplicate');
    assert.equal(await call('start', ['blinker_settings']), 'opened');
    assert.deepEqual(executed, [['settings', 'commit', undefined], ['tools', 'open', 'bluetooth'], ['drive', 'execute', 'lane_left'],
      ['settings', 'prepare', name], ['settings', 'commit', undefined], ['drive', 'execute', 'lane_left']]);

    await page.goto(base + '/system/diagnostics/assistant');
    await panel.locator('#assistantDisconnect').click();
    await panel.locator('#assistantDisconnect:disabled').waitFor();
    assert.deepEqual([seen, Object.keys(grants)], [['disconnect'], []]);
    assert.deepEqual(await permissions.getByRole('button').allTextContents(), off);
    assert.ok(await page.evaluate(() => !Object.keys(localStorage).some(key => /assistant/.test(key))));
  } finally {
    await page.unroute(relayUrl, relay);
    await page.unroute(deviceUrl, device);
  }
}
