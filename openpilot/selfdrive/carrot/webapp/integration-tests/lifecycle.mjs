import assert from 'node:assert/strict';
import { once } from 'node:events';
import { mkdirSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { join } from 'node:path';
import { setTimeout as wait } from 'node:timers/promises';

export async function verifyLifecycle(root, host) {
  const registrations = [];
  const receiver = createServer(async (req, res) => {
    const chunks = [];
    for await (const chunk of req) chunks.push(chunk);
    registrations.push({ path: req.url, method: req.method, body: JSON.parse(Buffer.concat(chunks)) });
    res.end('private receiver message');
  });
  receiver.listen(0, '127.0.0.1');
  await once(receiver, 'listening');
  try {
    mkdirSync(join(root, 'lifecycle'));
    mkdirSync(join(root, 'tmp'));
    writeFileSync(join(root, 'heartbeat-port'), String(receiver.address().port));
    const params = { GithubUsername: 'test-driver', IsOnroad: '0', IsOffroad: '1', Version: 'test-version' };
    for (const [name, value] of Object.entries(params)) writeFileSync(join(root, 'params/d', name), value);

    const path = 'system/heartbeat';
    await host('read', api => api(path, 'GET', undefined, 503));
    assert.equal(registrations.length, 0);
    for (let count = 1; count <= 2; count++) {
      await host('full', async api => {
        let result = await api(path);
        for (let i = 0; result.ok === null && i < 100; i++) {
          await wait(25);
          result = await api(path);
        }
        assert.deepEqual(result, { ok: true, checked_at: result.checked_at, message: 'registered', local_ip: null });
        assert.ok(Number.isSafeInteger(result.checked_at) && result.checked_at > 0);
        assert.deepEqual(await api(path), result);
      });
      assert.equal(registrations.length, count);
      const { body, path: endpoint, method } = registrations.at(-1);
      assert.equal(method, 'POST');
      assert.equal(endpoint, '/heartbeat');
      assert.equal(body.github_id, params.GithubUsername);
      assert.equal(body.version, params.Version);
      assert.equal(body.local_ip, '0.0.0.0');
      assert.equal(body.is_onroad, false);
    }
  } finally {
    receiver.close();
    await once(receiver, 'close');
  }
}
