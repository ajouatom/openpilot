// Called only by the private boot rehearsal. No host checkout or real remote is used.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { generateKeyPairSync, sign } from 'node:crypto';
import { mkdirSync, readFileSync, renameSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { digest } from '../deploy/inputs.mjs';
import { stageOffline, treeDigest } from '../deploy/offline.mjs';
import { carrot, commitAll, createCheckout, git, input, json, offlineHost, present, raw } from './offline-host.mjs';
import { mediaFixture } from './offline-media.mjs';

function client(base) {
  return async function api(path, method = 'GET', body, expected = 200) {
    const response = await fetch(base + '/api/v1/' + path, {
      method, headers: { Origin: base, 'Content-Type': 'application/json' },
      body: JSON.stringify(body), signal: AbortSignal.timeout(15000),
    });
    assert.equal(response.status, expected, method + ' ' + path + ' returned ' + response.status);
    return response.json();
  };
}

async function checkPreview(base, repo, head, brightness, media) {
  const api = client(base);
  const features = new Set((await api('capabilities')).supported_features);
  for (const name of ['update_status', 'check_update', 'commit_history', 'update_remotes', 'remote_branches',
    'save_update_remote', 'apply_update', 'submit_update', 'list_jobs', 'system_status',
    'update_setting', 'update_setting_unit', 'update_preferences']) {
    assert.ok(features.has(name), name);
  }
  for (const name of ['apply_power', 'save_update_policy', 'select_vehicle', 'update_stock_setting']) {
    assert.ok(!features.has(name), name);
  }
  await api('system/status');
  await media.check(base, api, features);
  const status = await api('system/update');
  assert.equal(status.branch, 'main');
  assert.equal(status.head, head);
  const history = await api('system/update/history', 'POST', { head, offset: 0, date: '', query: '' });
  assert.equal(history.commits[0].hash, head);
  const remotes = await api('system/update/remotes');
  assert.deepEqual(remotes.remotes, [{ name: 'origin', url: null }]);
  const branches = await api('system/update/branches', 'POST', { name: 'origin', expected: remotes.revision });
  assert.deepEqual(branches, [{ name: 'origin/main', hash: head }]);
  assert.equal((await api('system/update/check', 'POST')).state, 'current');

  // Verify the persisted job and the actual branch, not just HTTP acceptance.
  for (const [branch, name, key] of [
    ['main', 'review', '0123456789abcdef'], ['review', 'main', '0123456789abcdee'],
  ]) {
    const request = { action: 'resume', branch, name, head, target: head, key };
    const job = await api('system/update/jobs', 'POST', request, 202);
    assert.equal(job.kind, 'git_update');
    const after = await api('system/update?after_change=true');
    assert.equal(after.head, head);
    assert.equal(after.branch, name);
    assert.equal(git(repo, 'branch', '--show-current'), name);
    assert.equal((await api('jobs/' + job.job_id)).status, 'succeeded');
  }

  const name = 'ShowCustomBrightness';
  const snapshot = () => api('settings/snapshot');
  const save = (value, version) => api('settings/value', 'PATCH', { name, value, expected_version: version });
  const initial = await snapshot();
  assert.equal(initial.values[name], 37);
  const saved = await save(42, initial.versions[name]);
  try {
    assert.equal(readFileSync(brightness, 'utf8'), '42');
    assert.equal((await snapshot()).values[name], 42);
  } finally {
    await save(initial.values[name], saved.version);
  }
  assert.equal(readFileSync(brightness, 'utf8'), '37');
  assert.equal((await snapshot()).values[name], 37);
}

export async function exercisePreview({ work, address, catalog, candidate, start }) {
  const { root, repo, trust, bootstrap, normal, next, install, boot } = offlineHost(work, address, candidate);
  const bundle = join(work, 'releases/7000', candidate);
  const { arch, openpilot_commit: commit } = json(join(bundle, 'manifest.json'));
  const staged = join(work, 'preview-stage');
  const archive = join(work, 'preview.tar.gz');
  const remote = join(work, 'preview-origin');
  const brightness = join(work, 'data/params/d/ShowCustomBrightness');
  renameSync(root, root + '.ordinary');
  mkdirSync(trust, { recursive: true });
  mkdirSync(join(work, 'tmp'), { recursive: true });
  mkdirSync(join(root, 'jobs'));
  const ledger = join(root, 'jobs/jobs-v1.json');
  writeFileSync(ledger, '{');

  // Pull the signed delivery into an existing checkout. The test uses a
  // synthetic source tree and preserves the binary's compiled source ID.
  createCheckout(work, remote, catalog);
  writeFileSync(join(remote, input), 'preview');
  commitAll(remote, 'preview source');
  git(work, 'clone', '-q', '--no-local', remote, repo);
  const { publicKey, privateKey } = generateKeyPairSync('ed25519');
  writeFileSync(join(trust, 'current.pub'), raw(publicKey));
  execFileSync('tar', ['-C', bundle, '-czf', archive, '.']);
  const approval = stageOffline(staged, archive, {
    format: 2, arch, commit, tree: treeDigest(remote), sha256: digest(archive),
  });
  assert.equal(json(approval).format, 2);
  writeFileSync(join(dirname(approval), 'current.pub'), raw(publicKey));
  writeFileSync(join(dirname(approval), 'release.sig'), sign(null, readFileSync(approval), privateKey));
  for (const folder of ['web', 'web_prebuilt']) {
    renameSync(join(staged, folder), join(remote, carrot, folder));
  }
  commitAll(remote, 'signed preview');
  git(repo, 'pull', '-q', '--ff-only');
  const checkout = git(repo, 'rev-parse', 'HEAD');
  assert.equal(checkout, git(remote, 'rev-parse', 'HEAD'));
  git(repo, 'switch', '-q', '-c', 'tampered');
  writeFileSync(join(repo, input), 'mismatch');
  commitAll(repo, 'alter signed tree');
  install(false, /release tree mismatch/);
  git(repo, 'switch', '-q', 'main');
  // A previous pull was staged while waiting for DHCP. A bad delivery must
  // preserve that proposal, a verified replacement must take its place.
  const queued = { build: 'a'.repeat(40) + '-' + arch + '-candidate' };
  writeFileSync(next, JSON.stringify(queued));
  const signature = join(repo, carrot, 'web_prebuilt', arch, 'release.sig');
  writeFileSync(signature, Buffer.alloc(64));
  install(false, /untrusted release signature/);
  git(repo, 'restore', '--', signature);
  writeFileSync(join(repo, input), 'dirty');
  install(false);
  git(repo, 'restore', '--', input);
  git(repo, 'branch', 'review');
  assert.deepEqual(json(next), queued);
  install(true, undefined, commit);
  assert.deepEqual(json(next), { build: candidate });
  const media = mediaFixture(work);
  await start(base => checkPreview(base, repo, checkout, brightness, media));
  assert.equal(git(repo, 'status', '--porcelain'), '');
  assert.equal(readFileSync(ledger, 'utf8'), '{');
  assert.ok(present(join(root, 'jobs-7000/jobs-v1.json')));

  // A signed preview remains enabled on normal restart. Its independent
  // recovery copy must always boot with ordinary read-only capabilities.
  install(true, undefined, commit);
  assert.ok(!present(next));
  await start(async base => {
    const api = client(base);
    const caps = await api('capabilities');
    assert.ok(caps.supported_features.includes('submit_update'));
    assert.ok(caps.supported_features.includes('update_setting'));
    assert.deepEqual(await api('logs/recent'), { segment: media.segment });
  });
  writeFileSync(join(normal, 'static/intro.html'), 'damaged');
  await boot(bootstrap, candidate, base => media.checkRecovery(client(base)));
  assert.equal(readFileSync(brightness, 'utf8'), '37');
  assert.equal(readFileSync(ledger, 'utf8'), '{');
  renameSync(repo, repo + '.preview');
  renameSync(root, root + '.preview');
  renameSync(root + '.ordinary', root);
  console.log('Device preview: signed Git pull, source checks, local Git jobs, media playback and downloads, brightness restoration and read-only recovery passed');
}
