// Called only by the private boot rehearsal. No host checkout or real remote is used.
import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { mkdirSync, readFileSync, renameSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { digest } from '../deploy/inputs.mjs';
import { stageOffline, treeDigest } from '../deploy/offline.mjs';
import { carrot, commitAll, createCheckout, git, input, json, offlineHost, present } from './offline-host.mjs';
import { deviceFixture, exerciseLive, paramTimes } from './offline-device.mjs';
import { mediaFixture } from './offline-media.mjs';
import { profileFixture } from './offline-profiles.mjs';
import { restoreFixture } from './offline-restore.mjs';

function client(base) {
  return async function api(path, method = 'GET', body, expected = 200) {
    const response = await fetch(base + '/api/v1/' + path, {
      method, headers: { Origin: base, 'Content-Type': 'application/json' },
      body: JSON.stringify(body), signal: AbortSignal.timeout(15000),
    });
    assert.equal(response.status, expected, method + ' ' + path + ' returned ' + response.status);
    if (response.status !== 204) return response.json();
  };
}

async function checkPreview(base, repo, head, brightness, media, settings) {
  const api = client(base);
  const features = new Set((await api('capabilities')).supported_features);
  for (const name of ['update_status', 'check_update', 'commit_history', 'update_remotes', 'remote_branches',
    'save_update_remote', 'apply_update', 'submit_update', 'list_jobs', 'system_status',
    'update_setting', 'update_setting_unit', 'update_preferences', 'update_worktree', 'settings_history']) {
    assert.ok(features.has(name), name);
  }
  await api('system/status');
  await media.check(base, api, features);
  const status = await api('system/update');
  assert.equal(status.branch, 'main');
  assert.equal(status.head, head);
  assert.deepEqual(await api('system/update/worktree'), { staged: 0, unstaged: 0 });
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
  assert.ok(initial.items.AddedLater);
  const saved = await save(42, initial.versions[name]);
  try {
    assert.equal(readFileSync(brightness, 'utf8'), '42');
    assert.equal((await snapshot()).values[name], 42);
  } finally {
    await save(initial.values[name], saved.version);
  }
  assert.equal(readFileSync(brightness, 'utf8'), '37');
  assert.equal((await snapshot()).values[name], 37);
  const { changes, check } = await api('settings/history?name=' + name);
  assert.equal(check.broken_at, null);
  assert.deepEqual(changes.slice(0, 2).map(row => row.next), [37, 42]);
  for (const fixture of settings) await fixture.check(api, features);
}

export async function exercisePreview({
  work, address, catalog, candidate, children, exe, reply, runOnce, start, startLive,
}) {
  const { root, repo, bootstrap, normal, next, install, boot } = offlineHost(work, address, candidate);
  const bundle = join(work, 'releases/7000', candidate);
  const { arch, openpilot_commit: commit } = json(join(bundle, 'manifest.json'));
  const staged = join(work, 'preview-stage');
  const archive = join(work, 'preview.tar.gz');
  const remote = join(work, 'preview-origin');
  const brightness = join(work, 'data/params/d/ShowCustomBrightness');
  renameSync(root, root + '.ordinary');
  mkdirSync(root);
  mkdirSync(join(work, 'tmp'), { recursive: true });
  mkdirSync(join(root, 'jobs'));
  const ledger = join(root, 'jobs/jobs-v1.json');
  writeFileSync(ledger, '{');
  // Everything but the last part runs with the queue readers switched off.
  writeFileSync(join(root, 'live-queue'), 'off\n');

  // Pull the delivery into an existing checkout. The test uses a
  // synthetic source tree and preserves the binary's compiled source ID.
  createCheckout(work, remote, catalog);
  writeFileSync(join(remote, input), 'preview');
  commitAll(remote, 'preview source');
  git(work, 'clone', '-q', '--no-local', remote, repo);
  execFileSync('tar', ['-C', bundle, '-czf', archive, '.']);
  const approval = stageOffline(staged, archive, {
    format: 2, arch, commit, tree: treeDigest(remote), sha256: digest(archive),
  });
  assert.equal(json(approval).format, 2);
  for (const folder of ['web', 'web_prebuilt']) {
    renameSync(join(staged, folder), join(remote, carrot, folder));
  }
  commitAll(remote, 'preview');
  // A later commit can bring settings that this build has never seen.
  const settingsFile = join(remote, 'openpilot/selfdrive/carrot_settings.json');
  const later = json(settingsFile);
  later.params.push({ ...later.params.find(p => p.name === 'ShowCustomBrightness'), name: 'AddedLater' });
  writeFileSync(settingsFile, JSON.stringify(later));
  commitAll(remote, 'add a setting');
  git(repo, 'pull', '-q', '--ff-only');
  const checkout = git(repo, 'rev-parse', 'HEAD');
  assert.equal(checkout, git(remote, 'rev-parse', 'HEAD'));
  // A previous pull was staged while waiting for DHCP. A bad delivery must
  // preserve that proposal, a verified replacement must take its place.
  const queued = { build: 'a'.repeat(40) + '-' + arch + '-candidate' };
  writeFileSync(next, JSON.stringify(queued));
  const page = join(repo, carrot, 'web_prebuilt', arch, 'package/static/index.html');
  writeFileSync(page, 'damaged');
  install(false);
  git(repo, 'restore', '--', page);
  git(repo, 'branch', 'review');
  assert.deepEqual(json(next), queued);
  writeFileSync(join(repo, input), 'dirty');
  install(true, undefined, commit);
  git(repo, 'restore', '--', input);
  assert.deepEqual(json(next), { build: candidate });
  const media = mediaFixture(work);
  const device = deviceFixture(work);
  const settings = [device, profileFixture(work), restoreFixture(work)];
  await start(base => checkPreview(base, repo, checkout, brightness, media, settings));
  assert.ok(!device.held());
  assert.equal(git(repo, 'status', '--porcelain'), '');
  assert.equal(readFileSync(ledger, 'utf8'), '{');
  assert.ok(present(join(root, 'jobs-7000/jobs-v1.json')));

  // A signed preview remains enabled on normal restart. Its independent
  // recovery copy must always boot with ordinary read-only capabilities.
  install(true, undefined, commit);
  assert.ok(!present(next));
  const untouched = paramTimes(work);
  // Another owner of the schedule must cost only the schedule.
  const owner = spawn('flock', ['--no-fork', device.lock, 'sh', '-c', 'echo held; exec cat >/dev/null']);
  assert.equal((await once(owner.stdout, 'data'))[0].toString().trim(), 'held');
  await start(async base => {
    assert.deepEqual(paramTimes(work), untouched);
    owner.stdin.end();
    assert.equal(runOnce('external').status, 0);
    const api = client(base);
    const caps = await api('capabilities');
    assert.ok(caps.supported_features.includes('submit_update'));
    assert.ok(caps.supported_features.includes('update_setting'));
    for (const fixture of [media, ...settings]) await fixture.checkRestart(api);
  });
  await exerciseLive({
    work, base: 'http://' + address + ':7000', children, exe, reply, start: startLive, client,
  });
  // The readers are on by default, but never in the recovery copy.
  assert.ok(!present(join(root, 'live-queue')));
  writeFileSync(join(normal, 'static/intro.html'), 'damaged');
  await boot(bootstrap, candidate, async base => {
    const api = client(base);
    for (const fixture of [media, ...settings]) await fixture.checkRecovery(api);
    assert.equal(await reply('slots'), '0 0 0 0 0 0 0 0 0 0 0 0 0');
  });
  assert.equal(readFileSync(brightness, 'utf8'), '37');
  assert.equal(readFileSync(ledger, 'utf8'), '{');
  renameSync(repo, repo + '.preview');
  renameSync(root, root + '.preview');
  renameSync(root + '.ordinary', root);
  console.log('Device preview: signed Git pull, source checks, device sources and their absence, local Git jobs, media playback and downloads, loopback upload, recording deletion, profiles, selected restore and read-only recovery passed');
}
