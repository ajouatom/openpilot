// Only the trial host talks to this loopback port. The bridge has no persistent store.
import assert from 'node:assert/strict';
import { createHash, randomBytes } from 'node:crypto';
import { once } from 'node:events';
import { mkdirSync, readFileSync, renameSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { join } from 'node:path';
import { json } from 'node:stream/consumers';
import { createBridge } from '../../../../../tools/carrot_assistant/bridge.mjs';
import { createSettingBridge } from '../../../../../tools/carrot_assistant/setting_bridge.mjs';
import { createToolsBridge, toolActions, toolPanels } from '../../../../../tools/carrot_assistant/tools_bridge.mjs';
import { createDriveBridge } from '../../../../../tools/carrot_assistant/drive_bridge.mjs';
import { checkPhoneVoice } from '../web/scripts/voice-browser.mjs';
import { verifyAssistantExecution } from './assistant-execution.mjs';

const path = 'assistant/connection';

const roles = ['settings', 'tools', 'drive'];
const id = () => randomBytes(32).toString('base64url');
const send = (api, role, body, status) => api('assistant/' + role, 'POST', body, status);

async function permissions(root, api, base) {
  const runtime = join(root, 'assistant-runtime/status.json');
  // Replace the file like its real publisher. A running job may read it at any moment.
  const publish = (stationary, age = 0) => {
    const next = join(root, '..', 'status.next');
    writeFileSync(next, JSON.stringify({ stationary, time: Number(process.hrtime.bigint()) / 1e9 - age }));
    renameSync(next, runtime);
  };
  const enable = { action: 'enable', confirmed: true };
  const grants = {};
  const features = (await api('capabilities')).supported_features;
  await send(api, 'settings', { ...enable, confirmed: false }, 400);
  publish(true, 10);
  await send(api, 'tools', enable, 409);
  for (const role of roles) {
    assert.ok(features.includes('assistant_' + role));
    publish(true);
    const issued = await send(api, role, enable);
    assert.equal(issued.status, 'granted');
    assert.match(issued.token, /^[A-Za-z0-9_-]{43}$/);
    grants[role] = issued.token;
    assert.deepEqual(await send(api, role, { action: 'inspect', token: issued.token }), { status: 'enabled' });
  }
  const inspect = (role, token) => send(api, role, { action: 'inspect', token });
  assert.deepEqual(await inspect('tools', grants.settings), { status: 'disabled' });
  const check = (role, command, status = 200, token = grants[role]) =>
    send(api, role, { action: 'classify', token, command }, status);
  const blocked = reason => ({ status: 'blocked', reason });
  const classified = target => ({ status: 'classified', target });
  const settings = createSettingBridge();
  const name = 'ShowCustomBrightness';
  const param = join(root, 'params/d', name);
  writeFileSync(param, '50');
  settings.queue('reader', 'read', { name });
  settings.queue('writer', 'prepare', { name, mode: 'delta', value: 5 });
  const read = settings.poll('reader');
  publish(false);
  await check('tools', read, 403, grants.settings);
  await check('tools', read, 400);
  assert.deepEqual(await check('settings', read), classified('setting_read'));
  assert.deepEqual(await check('settings', settings.poll('writer')), classified('setting_change'));
  assert.deepEqual(await check('settings', { ...read, name: 'DriverMonitoringEnabled' }), blocked('setting_unavailable'));
  assert.deepEqual(await check('settings', { ...read, expires_at: Date.now() - 1 }), blocked('expired'));
  await check('settings', { ...read, expires_at: Date.now() + 60_000 }, 400);
  await check('settings', { ...read, value: 200 }, 400);
  assert.equal(readFileSync(param, 'utf8'), '50');
  // The UI displays the automatic sentinel as the vehicle maximum, but it is not a relative base.
  writeFileSync(join(root, 'params/d/CruiseGapLevels'), '0');
  const gap = { ...settings.poll('writer'), name: 'CruiseGapLevels', value: -1 };
  assert.deepEqual(await check('settings', gap), blocked('setting_unavailable'));
  assert.deepEqual(await check('settings', { ...gap, mode: 'absolute', value: 2 }), classified('setting_change'));

  const tools = createToolsBridge();
  const tool = (operation, action) => {
    const owner = id();
    tools.queue(owner, operation, { action });
    return tools.poll(owner);
  };
  for (const panel of toolPanels) {
    assert.deepEqual(await check('tools', tool('open', panel)), classified('panel'));
  }
  for (const action of toolActions) {
    if (action === 'backup_settings') {
      publish(true);
      assert.deepEqual(await check('tools', tool('prepare', action)), classified('backup'));
      publish(false);
      continue;
    }
    const result = await check('tools', tool('prepare', action));
    if (action.startsWith('record_')) assert.deepEqual(result, classified('recording'));
    else if (action.startsWith('git_')) assert.deepEqual(result, blocked('unsupported'));
    else assert.deepEqual(result, blocked('state_unavailable'));
  }
  await check('tools', tool('prepare', 'run_shell'), 400);
  await check('tools', { ...tool('prepare', 'reboot'), path: 'external' }, 400);
  publish(true);
  assert.deepEqual(await check('tools', tool('prepare', 'reboot')), classified('power'));
  const commit = { id: id(), operation: 'commit', proposal_id: id(), expires_at: Date.now() + 10_000 };
  assert.deepEqual(await check('tools', commit), blocked('no_proposal'));
  await check('tools', { ...commit, action: 'reboot' }, 400);

  const drive = createDriveBridge();
  drive.queue('voice', { action: 'gap_set', value: 3 });
  const command = drive.poll('voice');
  assert.deepEqual(await check('drive', command), blocked('control_unavailable'));
  assert.deepEqual(await check('drive', { ...command, operation: 'status' }), blocked('no_request'));
  await check('drive', { ...command, value: 5 }, 400);
  await check('drive', { ...command, expires_at: Date.now() + 20_000 }, 400);
  assert.deepEqual(await send(api, 'drive', { action: 'speeds', token: grants.drive }), blocked('speed_unavailable'));
  await verifyAssistantExecution(root, api, grants, publish);
  await checkPhoneVoice(base, grants);
  publish(false);
  for (const role of ['drive', 'settings']) {
    assert.deepEqual(await send(api, role, { action: 'disable', token: grants[role] }), { status: 'disabled' });
    assert.deepEqual(await inspect(role, grants[role]), { status: 'disabled' });
  }
  await check('settings', read, 403);
  assert.deepEqual(await inspect('tools', grants.tools), { status: 'enabled' });
  return grants.tools;
}

// The bridge validates every acknowledgement with the relay's own schemas.
async function waiting({ api, bridge, linkedId, browser_token, answers }) {
  const poll = () => api(path, 'POST', { action: 'poll', browser_token });
  const answer = (id, receipt) => api(path, 'POST', { action: 'acknowledge', browser_token, id, receipt });
  const first = await poll();
  assert.equal(first.status, 'commands');
  assert.equal(first.drive_refused, false);
  assert.equal(first.screen.name, 'ShowCustomBrightness');
  assert.deepEqual(await answer(first.screen.id, { channel: 'screen', opened: true }), { status: 'acknowledged' });
  assert.equal(bridge.accountStatus(linkedId).command.status, 'opened');
  assert.equal((await poll()).screen, undefined);

  const change = bridge.accountSettingAction(linkedId, 'read', { name: 'ShowCustomBrightness' });
  const { settings } = await poll();
  assert.equal(settings.operation, 'read');
  const read = { status: 'read', name: settings.name, current: 50, min: 0, max: 200, step: 5 };
  await answer(settings.id, { channel: 'settings', outcome: { status: 'result', result: read } });
  assert.deepEqual((await change).result, read);
  const panel = bridge.accountToolsAction(linkedId, 'open', { action: 'bluetooth' });
  const { tools } = await poll();
  await answer(tools.id, { channel: 'tools', outcome: { status: 'result', result: { status: 'opened', action: 'bluetooth' } } });
  assert.equal((await panel).result.status, 'opened');
  const refused = bridge.accountToolsAction(linkedId, 'prepare', { action: 'reboot' });
  await answer((await poll()).tools.id, { channel: 'tools', outcome: { status: 'denied' } });
  assert.deepEqual((await refused).result, { status: 'failed', error: 'device_permission' });
  await api(path, 'POST', { action: 'acknowledge', browser_token, id: tools.id,
    receipt: { channel: 'drive', outcome: { status: 'denied' } } }, 400);

  // Driving and speed never reach a browser, whatever permission it holds.
  bridge.accountDriveAction(linkedId, { action: 'lane_left' });
  const speeds = bridge.accountSpeeds(linkedId);
  assert.deepEqual(await poll(), { status: 'commands', drive_refused: true });
  assert.equal(bridge.accountDriveStatus(linkedId).result.status, 'rejected');
  assert.deepEqual(await speeds, { status: 'unavailable', reason: 'no_fresh_data' });
  assert.deepEqual(answers.map(([op]) => op),
    ['ack', 'settings_ack', 'tools_ack', 'tools_ack', 'drive_ack', 'speed_read_ack']);
  assert.deepEqual(await poll(), { status: 'commands', drive_refused: false });
}

export async function checkAssistantHost(root, runHost) {
  let now = Date.now(), linkedId, pairingCode, origin;
  let interruptDisconnect = true;
  const answers = [];
  const bridge = createBridge({ now: () => now, isAccountLinked: id => id === linkedId });
  const server = createServer(async (req, res) => {
    const send = (status, data) => {
      const body = Buffer.from(JSON.stringify(data));
      res.writeHead(status, { 'Content-Type': 'application/json', 'Content-Length': body.length });
      res.end(body);
    };
    const op = /^\/bridge\/(create|account_code|inspect|disconnect|poll|ack|settings_ack|tools_ack|drive_ack|speed_read_ack)$/.exec(req.url)?.[1];
    if (!op || req.method !== 'POST' || !origin || req.headers.origin !== origin) return send(403, {});
    if (req.headers['content-type'] !== 'application/json') return send(400, {});
    try {
      const body = await json(req);
      if (op === 'create') {
        if (req.headers.authorization || Object.keys(body).length !== 1 || body.label !== new URL(origin).host) return send(400, {});
        const created = bridge.create(origin, body.label);
        pairingCode = created.pairing_code;
        return send(200, created);
      }
      const token = /^Bearer ([A-Za-z0-9_-]{43})$/.exec(req.headers.authorization)?.[1];
      const answer = op.endsWith('ack');
      if (!token || (!answer && Object.keys(body).length)) return send(400, {});
      if (answer) answers.push([op, body]);
      if (op === 'poll') now += 1000;
      if (op === 'disconnect' && interruptDisconnect) {
        interruptDisconnect = false;
        return send(503, {});
      }
      send(200, bridge.browser(token, origin, op, body));
    } catch (error) {
      send(error.status ?? 400, { error: 'private upstream detail' });
    }
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  try {
    writeFileSync(join(root, 'assistant-port'), String(server.address().port));
    for (const dir of ['assistant-runtime', 'power', 'videos', 'media', 'diagnostics']) mkdirSync(join(root, dir));
    await runHost('read', async api => {
      for (const role of roles) {
        assert.ok(!(await api('capabilities')).supported_features.includes('assistant_' + role));
        await send(api, role, { action: 'enable', confirmed: true }, 503);
      }
      assert.ok(!(await api('capabilities')).supported_features.includes('assistant_connection'));
      await api(path, 'POST', { action: 'create' }, 503);
    });
    await runHost('full', async (api, base) => {
      origin = base;
      const label = new URL(base).host;
      assert.ok((await api('capabilities')).supported_features.includes('assistant_connection'));
      const foreign = await fetch(base + '/api/v1/' + path, {
        method: 'POST', headers: { Origin: 'http://other.invalid', 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'create' }), signal: AbortSignal.timeout(5000),
      });
      assert.equal(foreign.status, 403);
      assert.equal((await foreign.json()).code, 'FORBIDDEN');

      // Check the exact public fields without printing any token or code on failure.
      let browser_token;
      async function request(action, status, fields = {}) {
        const payload = action === 'create' ? { action } : { action, browser_token };
        const reply = await api(path, 'POST', payload);
        assert.deepEqual(Object.keys(reply).sort(), ['status', ...Object.keys(fields)].sort());
        assert.ok(reply.status === status, action + ' expected ' + status);
        for (const [name, value] of Object.entries(fields)) {
          assert.ok(value instanceof RegExp ? value.test(reply[name]) : reply[name] === value, name);
        }
        return reply;
      }
      const create = () => request('create', 'created', { browser_token: /^[A-Za-z0-9_-]{43}$/, expires_at: now + 300000 });
      const code = () => request('code', 'code', { account_code: /^[A-F0-9]{20}$/, expires_at: now + 300000 });
      browser_token = (await create()).browser_token;
      const first = await code();
      now = first.expires_at;
      await request('inspect', 'expired');
      assert.throws(() => bridge.claimAccountCode(first.account_code), { status: 401 });

      browser_token = (await create()).browser_token;
      const old = await code();
      now += 1000;
      const fresh = await code();
      assert.throws(() => bridge.claimAccountCode(old.account_code), { status: 401 });
      await request('inspect', 'pending', { label, expires_at: fresh.expires_at });
      // A queued screen request must remain private to the bridge.
      const screen = bridge.pair(pairingCode);
      bridge.open(screen.connection_id, 'ShowCustomBrightness');
      await request('inspect', 'screen', { label });
      linkedId = bridge.claimAccountCode(fresh.account_code).id;
      await request('inspect', 'linked', { label });
      assert.equal(bridge.accountStatus(linkedId).command.status, 'queued');
      await waiting({ api, bridge, linkedId, browser_token, answers });
      // A relay interruption after revoking local permissions can be retried.
      const tools = await permissions(root, api, base);
      const owner = createHash('sha256').update(tools).digest('hex');
      const grants = join(root, 'data/state/assistant_tools_grants.json');
      assert.deepEqual(JSON.parse(readFileSync(grants, 'utf8')), { version: 1, grants: { [owner]: base } });
      const unlink = { action: 'disconnect', browser_token, credentials: { tools } };
      await api(path, 'POST', unlink, 503);
      assert.equal(Object.keys(JSON.parse(readFileSync(grants, 'utf8')).grants).length, 0);
      await request('inspect', 'linked', { label });
      assert.equal((await api(path, 'POST', unlink)).status, 'disconnected');
      assert.throws(() => bridge.accountStatus(linkedId), { status: 401 });
      await request('inspect', 'expired');
      await request('disconnect', 'disconnected');
    });
  } finally {
    server.close();
  }
  console.log('Assistant pairing, permissions, execution, replay and disconnect passed');
}
