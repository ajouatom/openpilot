// Only the trial host talks to this loopback port. The bridge has no persistent store.
import assert from 'node:assert/strict';
import { createHash, randomBytes } from 'node:crypto';
import { once } from 'node:events';
import { readFileSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { join } from 'node:path';
import { json } from 'node:stream/consumers';
import { createBridge } from '../../../../../tools/carrot_assistant/bridge.mjs';

const path = 'assistant/connection';

export async function checkAssistantHost(root, runHost) {
  let now = Date.now(), linkedId, pairingCode, origin;
  let interruptDisconnect = true;
  const bridge = createBridge({ now: () => now, isAccountLinked: id => id === linkedId });
  const server = createServer(async (req, res) => {
    const send = (status, data) => {
      const body = Buffer.from(JSON.stringify(data));
      res.writeHead(status, { 'Content-Type': 'application/json', 'Content-Length': body.length });
      res.end(body);
    };
    const op = /^\/bridge\/(create|account_code|inspect|disconnect)$/.exec(req.url)?.[1];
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
      if (!token || Object.keys(body).length) return send(400, {});
      if (op === 'disconnect' && interruptDisconnect) {
        interruptDisconnect = false;
        return send(503, {});
      }
      send(200, bridge.browser(token, origin, op));
    } catch (error) {
      send(error.status ?? 400, { error: 'private upstream detail' });
    }
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  try {
    writeFileSync(join(root, 'assistant-port'), String(server.address().port));
    await runHost('read', async api => {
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
      // A relay interruption after revoking local permissions can be retried.
      const tools = randomBytes(32).toString('base64url');
      const owner = createHash('sha256').update(tools).digest('hex');
      const grants = join(root, 'data/state/assistant_tools_grants.json');
      writeFileSync(grants, JSON.stringify({ version: 1, grants: { [owner]: base } }));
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
  console.log('Assistant access, code expiry, renewal, screen pairing, account linking and disconnect passed');
}
