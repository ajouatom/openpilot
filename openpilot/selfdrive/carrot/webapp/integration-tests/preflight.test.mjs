// PC/CI rehearsal only. Keep the package unsigned and all test keys and mutations in memory.
import assert from 'node:assert/strict';
import { generateKeyPairSync, hash, sign, verify } from 'node:crypto';
import { readdirSync, readFileSync } from 'node:fs';
import { join } from 'node:path';
import test from 'node:test';
import { brotliDecompressSync, gunzipSync, gzipSync } from 'node:zlib';
import { compressible, verifyVariant } from '../deploy/compression.mjs';

function readPackage(root) {
  const files = new Map();
  function walk(prefix) {
    for (const entry of readdirSync(join(root, prefix), { withFileTypes: true })) {
      const name = prefix + entry.name;
      if (entry.isDirectory()) walk(name + '/');
      else {
        assert.ok(entry.isFile(), 'Unexpected file type: ' + name);
        files.set(name, readFileSync(join(root, name)));
      }
    }
  }
  walk('');
  return files;
}

test('offline variants require an eligible source and bounded, exact decompression', () => {
  const name = 'static/assets/log.worker-DvFjX-pb.js';
  assert.match(name, compressible);
  for (const other of ['static/index.html', 'static/assets/plain.js', 'static/assets/logo-DvFjX-pb.png',
    'static/support/guest.html', 'static/assets/../' + name, name + '.br']) {
    assert.doesNotMatch(other, compressible);
  }
  const original = Buffer.alloc(256);
  const gzip = gzipSync(original);
  assert.throws(() => verifyVariant(name + '.gz', undefined, gzip), /missing/);
  assert.throws(() => verifyVariant(name + '.gz', gzip, gzip), /invalid/);
  assert.throws(() => verifyVariant(name + '.gz', Buffer.alloc(256, 1), gzip), /invalid encoding/);
  assert.throws(() => verifyVariant(name + '.gz', original.subarray(1), gzip), { code: 'ERR_BUFFER_TOO_LARGE' });
  assert.throws(() => verifyVariant(name + '.gz', original, Buffer.concat([gzip, Buffer.alloc(1)])), /invalid encoding/);
});

test('preflight package admission rehearsal', async t => {
  const [arch, machine] = { x64: ['x86_64', 62], arm64: ['aarch64', 183] }[process.arch];
  const files = readPackage(join(process.env.RUNNER_TEMP, 'carrot-web-' + arch));
  const raw = files.get('manifest.json');
  files.delete('manifest.json');
  const manifest = JSON.parse(raw);
  const { publicKey, privateKey } = generateKeyPairSync('ed25519');
  const signature = sign(null, raw, privateKey);
  const api = JSON.parse(readFileSync('schemas/openapi.json')).info.version;
  const expected = {
    kind: 'preflight', arch, build_id: process.env.CARROT_WEB_BUILD_ID, server_build_id: process.env.CARROT_WEB_BUILD_ID,
    api_version: api, protocol_version: Number(api.split('.')[0]),
    token_rule: JSON.parse(readFileSync('web/packages/tokens/dist/tokens.manifest.json')).ruleVersion,
  };
  if (process.env.GITHUB_SHA) expected.openpilot_commit = process.env.GITHUB_SHA;
  const inputs = {
    'schemas/openapi.json': 'schemas/openapi.json',
    'car.capnp': '../../../../opendbc_repo/opendbc/car/car.capnp',
    'big_model_catalog.py': '../../../common/big_model_catalog.py',
    'model_library.py': '../../modeld/model_library.py',
    'params_keys.h': '../../../common/params_keys.h',
    'log.capnp': '../../../cereal/log.capnp',
    'languages.json': '../../ui/translations/languages.json',
    'schemas/cereal.lock.json': 'schemas/cereal.lock.json',
    'schemas/agnos.lock.json': 'schemas/agnos.lock.json',
    'uv.lock': '../../../../uv.lock',
    'carrot_settings.json': '../../carrot_settings.json',
  };
  const required = ['carrot-web', 'tokens.css', 'tokens.manifest.json', 'static/index.html', 'static/intro.html'];

  // Model the unpacked bytes only. No reservation or writes on the runner's filesystem.
  const size = payload => [...payload.values()].reduce((total, bytes) => total + bytes.length, 0);
  const budget = raw.length + size(files);
  function check(bytes, proof, payload = files, available = budget) {
    if (!proof || !verify(null, bytes, publicKey, proof)) throw new Error('SIGNATURE');
    const candidate = JSON.parse(bytes);
    for (const [key, value] of Object.entries(expected)) {
      if (candidate[key] !== value) throw new Error('INCOMPATIBLE ' + key);
    }
    for (const [key, path] of Object.entries(inputs)) {
      if (candidate.inputs_sha256[key] !== hash('sha256', readFileSync(path))) throw new Error('SCHEMA ' + key);
    }
    const digests = candidate.files_sha256;
    if (required.some(name => !payload.has(name)) || Object.keys(digests).length !== payload.size) throw new Error('INVENTORY');
    for (const [name, data] of payload) {
      if (hash('sha256', data) !== digests[name]) throw new Error('DIGEST ' + name);
    }
    const elf = payload.get('carrot-web');
    if (elf.subarray(0, 6).toString('hex') !== '7f454c460201' || elf.readUInt16LE(18) !== machine) throw new Error('ELF');
    if (bytes.length + size(payload) > available) throw new Error('SPACE');
  }

  await t.test('exact unpacked budget passes, one byte short fails', () => {
    check(raw, signature);
    assert.throws(() => check(raw, signature, files, budget - 1), { message: 'SPACE' });
  });
  await t.test('device and guest scripts, styles and SVGs have smaller, matching representations', () => {
    for (const [suffix, decode] of [['.gz', gunzipSync], ['.br', brotliDecompressSync]]) {
      const formats = new Set();
      for (const [name, bytes] of files) {
        if (!name.endsWith(suffix)) continue;
        const source = name.slice(0, -suffix.length);
        assert.match(source, compressible);
        const original = files.get(source);
        assert.ok(original && bytes.length < original.length, name);
        assert.ok(decode(bytes, { maxOutputLength: original.length }).equals(original), name);
        formats.add((source.startsWith('static/support/') ? 'guest.' : 'device.') + source.split('.').at(-1));
      }
      assert.deepEqual(formats, new Set(['device.js', 'device.css', 'device.svg', 'guest.js', 'guest.css', 'guest.svg']));
    }
  });
  await t.test('missing signature, wrong signer and altered manifest', () => {
    const other = sign(null, raw, generateKeyPairSync('ed25519').privateKey);
    assert.throws(() => check(raw, null), { message: 'SIGNATURE' });
    assert.throws(() => check(raw, other), { message: 'SIGNATURE' });
    assert.throws(() => check(Buffer.concat([raw, Buffer.from(' ')]), signature), { message: 'SIGNATURE' });
  });
  await t.test('missing, extra and damaged payload files', () => {
    const missing = new Map(files);
    missing.delete('static/intro.html');
    assert.throws(() => check(raw, signature, missing), { message: 'INVENTORY' });
    assert.throws(() => check(raw, signature, new Map(files).set('extra', Buffer.alloc(0))), { message: 'INVENTORY' });
    const damaged = new Map(files).set('static/index.html', Buffer.from('changed'));
    assert.throws(() => check(raw, signature, damaged), { message: 'DIGEST static/index.html' });
  });
  await t.test('valid test signature cannot override target or schema differences', () => {
    function reject(changes, message) {
      const bytes = Buffer.from(JSON.stringify({ ...manifest, ...changes }));
      assert.throws(() => check(bytes, sign(null, bytes, privateKey)), { message });
    }
    for (const key of Object.keys(expected)) reject({ [key]: 'mismatch' }, 'INCOMPATIBLE ' + key);
    for (const key of Object.keys(inputs)) {
      reject({ inputs_sha256: { ...manifest.inputs_sha256, [key]: '0'.repeat(64) } }, 'SCHEMA ' + key);
    }
  });
});
