import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';

const names = { public: 'MapboxPublicKey', secret: 'MapboxSecretKey' };
const tokens = { public: 'pk.first.hidden-fixture-public.last', secret: 'sk.first.hidden-fixture-secret.last' };
const replacement = 'sk.other.hidden-fixture-replaced.done';
const path = 'mapbox/tokens';

// Check success and error bodies alike, including masked values and revisions.
async function request(api, ...args) {
  const response = await api(...args);
  assert.ok(!JSON.stringify(response).includes('hidden-fixture'), 'Mapbox token content in response');
  return response;
}

function checkStatus(status, masked) {
  assert.match(status.revision, /.+/);
  assert.deepEqual(status, { configured: !!masked, masked, revision: status.revision });
}

export async function verifyMapbox(root, runHost) {
  const stored = key => readFileSync(join(root, 'params/d', names[key]), 'utf8');
  const state = {};
  async function capabilities(api, writable) {
    const features = (await api('capabilities')).supported_features;
    assert.ok(features.includes('read_mapbox'));
    for (const op of ['save_mapbox', 'check_mapbox']) assert.equal(features.includes(op), writable, op);
  }
  async function save(api, key, token, masked) {
    const expected = state[key].revision;
    const saved = await request(api, path, 'PATCH', { key, expected, token });
    checkStatus(saved, masked);
    assert.notEqual(saved.revision, expected);
    assert.equal(stored(key), token ?? '');
    state[key] = saved;
    assert.deepEqual(await request(api, path), state);
  }
  // Secret validation only checks the format and never contacts Mapbox.
  const validate = (api, token, status) =>
    request(api, 'mapbox/validate', 'POST', { key: 'secret', token }, status);

  await runHost('full', async api => {
    await capabilities(api, true);
    Object.assign(state, await request(api, path));
    for (const key of Object.keys(names)) checkStatus(state[key], '');
    assert.deepEqual(await validate(api), { result: 'missing' });
    assert.deepEqual(await validate(api, tokens.secret), { result: 'format_only' });
    assert.deepEqual(await validate(api), { result: 'missing' });
    await save(api, 'public', tokens.public, 'pk.first…last');
    await save(api, 'secret', tokens.secret, 'sk.first…last');
    assert.deepEqual(await validate(api), { result: 'format_only' });
    assert.deepEqual(await validate(api, 'sk.short'), { result: 'invalid' });
    const edit = { key: 'secret', expected: state.secret.revision };
    for (const body of [edit, { ...edit, token: '' }, { ...edit, token: tokens.public }]) {
      assert.equal((await request(api, path, 'PATCH', body, 400)).code, 'INVALID_REQUEST');
    }
    await save(api, 'secret', replacement, 'sk.other…done');
    assert.equal((await request(api, path, 'PATCH', { ...edit, token: null }, 409)).code, 'CONFLICT');
    assert.equal(stored('secret'), replacement);
    const backup = await request(api, 'system/backup');
    for (const name of Object.values(names)) assert.ok(!Object.hasOwn(backup, name));
  });

  for (const mode of ['read', 'brightness']) {
    await runHost(mode, async api => {
      await capabilities(api, false);
      assert.deepEqual(await request(api, path), state);
      await request(api, path, 'PATCH', { key: 'secret', expected: state.secret.revision, token: null }, 503);
      await validate(api, tokens.secret, 503);
      assert.deepEqual(await request(api, path), state);
    });
  }

  await runHost('full', async api => {
    assert.deepEqual(await request(api, path), state);
    await save(api, 'secret', null, '');
    assert.deepEqual(await validate(api), { result: 'missing' });
    await save(api, 'public', null, '');
  });
  console.log('Mapbox masking, offline validation, replacement, access restrictions and clear passed');
}
