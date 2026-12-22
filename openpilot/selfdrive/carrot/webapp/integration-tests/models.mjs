// The fixture uses the branch's catalog, never its payload URLs or live caches.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { copyFileSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join, parse } from 'node:path';

const sha = bytes => createHash('sha256').update(bytes).digest('hex');
const bytes = Buffer.from('temporary model');
const digest = sha(bytes);
const boot = 'fixture-boot';
const runtime = sha('temporary runtime');
const failure = JSON.stringify({ pickle_sha256: digest, boot_id: 'earlier', phase: 'load', rejected: true }) + '\n';

export function prepareModels(root) {
  const source = new URL('../../../modeld/model_catalog/', import.meta.url);
  const catalog = JSON.parse(readFileSync(new URL('catalog.json', source)));
  const [selected, entry] = Object.entries(catalog).find(([, row]) => !row.retired && row.egpu.filename.endsWith('.pkl'));
  const cache = join(root, 'models');
  const installed = join(cache, 'precompiled', digest);
  const kernel = join(root, 'proc/sys/kernel/random');
  for (const folder of [installed, kernel, join(root, 'catalog')]) mkdirSync(folder, { recursive: true });
  for (const { jetson_spec: file } of Object.values(catalog)) {
    if (!/^[\w.-]+\.json$/.test(file)) throw new Error('Unexpected spec path');
    copyFileSync(new URL(file, source), join(root, 'catalog', file));
  }
  const model = { ...entry.egpu, url: 'https://example.invalid/model.pkl', size: bytes.length, sha256: digest };
  entry.egpu = model;
  const { name, ext } = parse(model.filename);
  writeFileSync(join(root, 'catalog/catalog.json'), JSON.stringify(catalog));
  writeFileSync(join(kernel, 'boot_id'), boot);
  writeFileSync(join(cache, 'selection.json'), JSON.stringify({ selected }));
  writeFileSync(join(cache, 'boot-selection.json'), JSON.stringify({ boot, selected, internal: 'cd210' }));
  writeFileSync(join(cache, 'state.json'), JSON.stringify({ active: model, previous: null }));
  writeFileSync(join(cache, name + '-' + digest.slice(0, 16) + ext), bytes);
  writeFileSync(join(installed, 'installed.json'), JSON.stringify({ pickle: { sha256: digest }, runtime: { sha256: runtime } }));
  writeFileSync(join(installed, 'last_failure.json'), failure);
  writeFileSync(join(installed, 'rejected'), digest);
  for (const field of ['UsbGpuHardwareSeen', 'UsbGpuLoading', 'UsbGpuActive']) {
    writeFileSync(join(root, 'params/d', field), '1');
  }
}

export async function verifyModels(root, api) {
  const path = 'system/models';
  const retry = path + '/retry';
  const { gpu, external } = await api(path);
  assert.ok(gpu.blocked && gpu.retry_key && gpu.seen);
  const key = gpu.retry_key;
  const choice = external.options.find(row => !row.downloaded && !row.jetson_only);
  const change = { kind: 'external', expected: external.pending, id: choice.id };
  const next = await api(path, 'PATCH', change);
  assert.equal(next.external.current, external.current);
  assert.equal(next.external.pending, choice.id);
  assert.equal(next.gpu.retry_key, null);
  assert.equal((await api(retry, 'POST', { key }, 409)).code, 'CONFLICT');
  await api(path, 'PATCH', { kind: 'external', id: external.pending, expected: choice.id });
  const saved = await api(retry, 'POST', { key });
  assert.ok(saved.gpu.retry_pending && !saved.gpu.retry_key);
  assert.equal(saved.external.current, external.current);
  const dir = join(root, 'models/precompiled', digest);
  assert.deepEqual(JSON.parse(readFileSync(join(dir, 'retry_request.json'))), {
    boot_id: boot, binding: { pickle_sha256: digest, runtime_sha256: runtime, failure_sha256: sha(failure) },
  });
  assert.equal(readFileSync(join(dir, 'rejected'), 'utf8'), digest);
  assert.equal(readFileSync(join(dir, 'last_failure.json'), 'utf8'), failure);
  console.log('Model host passed: stale retry, re-selection, installer binding and original failure preserved');
}
