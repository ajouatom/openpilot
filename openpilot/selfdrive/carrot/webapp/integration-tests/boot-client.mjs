// Exercise the listening address inside the isolated boot test's network namespace.
import assert from 'node:assert/strict';
import { request } from 'node:http';
import { text } from 'node:stream/consumers';

const key = 'ShowCustomBrightness';
const upgrade = {
  Connection: 'Upgrade', Upgrade: 'websocket', 'Sec-WebSocket-Version': '13',
  'Sec-WebSocket-Key': 'dGhlIHNhbXBsZSBub25jZQ==',
};

export async function checkAccess(base, build, brightness) {
  // node:http lets us vary Host independently of the actual TCP destination.
  async function send(path, expected, method = 'GET', body, headers = {}) {
    const response = await new Promise((resolve, reject) => {
      const req = request(base + path, {
        method, agent: false, signal: AbortSignal.timeout(5000),
        headers: { Origin: base, ...headers },
      }, resolve);
      req.once('error', reject);
      req.once('upgrade', (res, socket) => {
        socket.destroy();
        resolve(res);
      });
      if (body !== undefined) req.setHeader('Content-Type', 'application/json');
      req.end(JSON.stringify(body));
    });
    const { statusCode, headers: received } = response;
    const data = statusCode === 101 ? '' : await text(response);
    assert.equal(statusCode, expected, method + ' ' + path + ' returned ' + statusCode);
    assert.equal(received['access-control-allow-origin'], undefined);
    if (expected === 101) {
      assert.equal(received['sec-websocket-accept'], 's3pPLMBiTxaQ9kYGzzhZRbK+xOo=');
    } else if (path.startsWith('/api/')) {
      const result = JSON.parse(data);
      if (expected >= 400) {
        const codes = { 400: 'INVALID_REQUEST', 403: 'FORBIDDEN', 409: 'CONFLICT', 503: 'UNAVAILABLE' };
        assert.equal(result.code, codes[expected], path);
      }
      return result;
    }
    return data;
  }

  const api = (path, ...args) => send('/api/v1/' + path, ...args);
  const snapshot = () => api('settings/snapshot', 200);
  assert.equal((await api('health', 200)).server_build_id, build);
  const caps = await api('capabilities', 200);
  assert.equal(caps.server_build_id, build);
  const features = new Set(caps.supported_features);
  assert.ok(features.has('settings_snapshot'));
  assert.equal(features.has('update_setting'), brightness);
  for (const name of ['update_preferences', 'cancel_job', 'clear_finished_jobs', 'submit_update', 'check_update']) {
    assert.equal(features.has(name), false, name);
  }
  for (const [path, title] of [['/settings', 'CarrotPilot'], ['/intro', 'Carrot Pilot']]) {
    const page = await send(path, 200);
    assert.ok(page.includes('<title>' + title + '</title>'), path);
    for (const pattern of [/src="(\/assets\/[\w.-]+\.js)"/, /href="(\/assets\/[\w.-]+\.css)"/]) {
      const asset = page.match(pattern)?.[1];
      assert.ok(asset, path + ' missing ' + pattern);
      assert.ok((await send(asset, 200)).length > 0, asset);
    }
  }

  const jobs = await api('jobs', 200);
  const initial = await snapshot();
  assert.equal(initial.values[key], 37);
  assert.deepEqual(Object.keys(initial.versions ?? {}), brightness ? [key] : []);
  const patch = { name: key, value: 42, expected_version: initial.versions?.[key] ?? 'old' };
  await api('stream', 101, 'GET', undefined, upgrade);
  for (const headers of [{ Origin: 'http://other.invalid' }, { Host: 'other.invalid' }]) {
    await api('settings/snapshot', 403, 'GET', undefined, headers);
    await api('settings/value', 403, 'PATCH', patch, headers);
    await api('stream', 403, 'GET', undefined, { ...upgrade, ...headers });
  }
  await api('web-settings', 503, 'PATCH', { web_language: 'en' });
  await api('jobs/finished', 503, 'DELETE');
  await api('system/update/check', 503, 'POST');
  await api('settings/value', brightness ? 400 : 503, 'PATCH', { ...patch, name: 'ShowModelView', value: 1 });
  if (brightness) {
    const saved = await api('settings/value', 200, 'PATCH', patch);
    const current = await snapshot();
    assert.equal(current.values[key], 42);
    try {
      assert.equal(saved.value, 42);
      assert.notEqual(saved.version, patch.expected_version);
      assert.equal(current.versions[key], saved.version);
      await api('settings/value', 409, 'PATCH', patch);
    } finally {
      await api('settings/value', 200, 'PATCH', {
        name: key, value: initial.values[key], expected_version: current.versions[key],
      });
    }
  } else {
    await api('settings/value', 503, 'PATCH', patch);
  }
  assert.deepEqual((await snapshot()).values, initial.values);
  assert.deepEqual(await api('jobs', 200), jobs);
}
