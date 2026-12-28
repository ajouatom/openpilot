import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const path = 'ssh-keys';
const username = 'fixture-one';
const replacement = 'fixture-two';
const writes = ['preview_ssh_keys', 'change_ssh_keys'];

function field(bytes) {
  const length = Buffer.alloc(4);
  length.writeUInt32BE(bytes.length);
  return Buffer.concat([length, bytes]);
}

function syntheticKey(byte) {
  const wire = Buffer.concat([field(Buffer.from('ssh-ed25519')), field(Buffer.alloc(32, byte))]);
  const blob = wire.toString('base64');
  const fingerprint = 'SHA256:' + createHash('sha256').update(wire).digest('base64').replace(/=+$/, '');
  return { blob, line: 'ssh-ed25519 ' + blob, summary: { kind: 'ed25519', fingerprint } };
}

const [first, rotated, second] = [1, 2, 3].map(syntheticKey);

function safe(result) {
  const json = JSON.stringify(result);
  for (const key of [first, rotated, second]) assert.ok(!json.includes(key.blob));
  assert.doesNotMatch(json, /fixture-comment|malformed-blob/);
  return result;
}

function checkStatus(result, username = '', key) {
  const { revision, updated_at } = safe(result);
  assert.ok(typeof revision === 'string' && revision.length > 0);
  if (key) assert.ok(Number.isSafeInteger(updated_at) && updated_at > 0);
  else assert.equal(updated_at, null);
  assert.deepEqual(result, {
    username, configured: !!key, key_count: key ? 1 : 0, fingerprints: key ? [key.summary] : [], updated_at, revision,
  });
}

async function preview(api, username, key) {
  const result = safe(await api(path + '/preview', 'POST', { username }));
  const { digest } = result;
  assert.ok(typeof digest === 'string' && digest.length > 0);
  assert.deepEqual(result, { username, key_count: 1, fingerprints: [key.summary], digest });
  return { action: 'save', username, digest };
}

// Catch writes of identical bytes as well as unexpected changes to SshEnabled.
function snapshot(dir) {
  return Object.fromEntries(readdirSync(dir).map(name => {
    const file = join(dir, name);
    const { ino, mtimeNs } = statSync(file, { bigint: true });
    return [name, [ino, mtimeNs, readFileSync(file)]];
  }));
}

export async function verifySshKeys(root, host) {
  const github = join(root, 'github');
  const params = join(root, 'params/d');
  const source = join(github, username + '.keys');
  mkdirSync(github);
  writeFileSync(source, first.line + ' fixture-comment-a\n' + first.line + ' fixture-comment-b\n');
  writeFileSync(join(github, replacement + '.keys'), second.line + '\n');
  writeFileSync(join(github, 'empty.keys'), '');
  writeFileSync(join(github, 'malformed.keys'), 'ssh-ed25519 malformed-blob fixture-comment\n');
  writeFileSync(join(params, 'SshEnabled'), '0');
  const before = snapshot(params);
  const stored = (status, user, key) => {
    checkStatus(status, user, key);
    assert.equal(readFileSync(join(params, 'GithubUsername'), 'utf8'), user);
    assert.equal(readFileSync(join(params, 'GithubSshKeys'), 'utf8').trim(), key.line);
    const files = snapshot(params);
    assert.equal(status.updated_at, Number(files.GithubSshKeys[1] / 1000000n));
    assert.deepEqual(files.SshEnabled, before.SshEnabled);
  };

  let saved;
  await host('full', async api => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['read_ssh_keys', ...writes]) assert.ok(features.includes(name), name);
    const initial = await api(path);
    checkStatus(initial);
    for (const [user, status] of [['bad_user', 400], ['missing', 404], ['empty', 422], ['malformed', 502]])
      safe(await api(path + '/preview', 'POST', { username: user }, status));
    const plan = await preview(api, username, first);
    assert.deepEqual(snapshot(params), before);

    saved = await api(path, 'PATCH', { ...plan, expected: initial.revision });
    stored(saved, username, first);
    assert.notEqual(saved.revision, initial.revision);
    const unchanged = snapshot(params);
    const repeat = { ...plan, expected: saved.revision };
    assert.deepEqual(await api(path, 'PATCH', repeat), saved);
    safe(await api(path, 'PATCH', { action: 'remove', expected: initial.revision }, 409));

    // The same username now serves different keys. The previous preview cannot authorize them.
    writeFileSync(source, rotated.line + ' fixture-comment-new\n');
    safe(await api(path, 'PATCH', repeat, 409));
    assert.deepEqual(snapshot(params), unchanged);
  });

  const persisted = snapshot(params);
  await host('read', async api => {
    const features = (await api('capabilities')).supported_features;
    assert.ok(features.includes('read_ssh_keys'));
    for (const name of writes) assert.ok(!features.includes(name), name);
    assert.deepEqual(await api(path), saved);
    await api(path + '/preview', 'POST', { username }, 503);
    await api(path, 'PATCH', { action: 'remove', expected: saved.revision }, 503);
  });
  assert.deepEqual(snapshot(params), persisted);

  await host('full', async api => {
    for (const [user, key] of [[username, rotated], [replacement, second]]) {
      const plan = await preview(api, user, key);
      const updated = await api(path, 'PATCH', { ...plan, expected: saved.revision });
      stored(updated, user, key);
      assert.notEqual(updated.revision, saved.revision);
      saved = updated;
    }
    const removed = await api(path, 'PATCH', { action: 'remove', expected: saved.revision });
    checkStatus(removed);
    assert.deepEqual(await api(path), removed);
    assert.deepEqual(snapshot(params), before);
  });
}
