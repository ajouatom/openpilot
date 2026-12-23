// Run via boot.sh --upgrade with two source-verified candidate archives.
// The driver stays fixed across both releases. No checkout programs run.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { generateKeyPairSync } from 'node:crypto';
import {
  copyFileSync, mkdirSync, readlinkSync, renameSync, writeFileSync,
} from 'node:fs';
import { join } from 'node:path';
import { digest } from '../deploy/inputs.mjs';
import { prepareDeviceParams } from './device-boot.mjs';
import {
  carrot, commitAll, createCheckout, deliverArchive, git, input, json, offlineHost, present, raw,
} from './offline-host.mjs';

const [mode, driver, first, second, work] = process.argv.slice(2);
const preview = mode === '--upgrade-preview';
async function checkPreview(base, build) {
  const response = await fetch(base + '/api/v1/capabilities', { signal: AbortSignal.timeout(5000) });
  const caps = await response.json();
  assert.equal(caps.server_build_id, build);
  for (const name of ['submit_update', 'update_setting', 'update_preferences']) {
    assert.ok(caps.supported_features.includes(name), name);
  }
}
const catalog = '../../carrot_settings.json';
function candidate(archive) {
  const m = JSON.parse(execFileSync('tar', ['-xOzf', archive, './manifest.json']));
  assert.equal(m.inputs_sha256['carrot_settings.json'], digest(catalog), 'expected matching settings catalog');
  return { archive, arch: m.arch, commit: m.openpilot_commit, build: m.build_id };
}
const a = candidate(first);
const b = candidate(second);
assert.equal(a.arch, b.arch);
assert.notEqual(a.commit, b.commit);
const { repo, trust, release, next, attempted, stable, current, binary, boot, install } =
  offlineHost(work, '192.0.2.10', a.build, preview ? checkPreview : undefined);
assert.notEqual(readlinkSync('/proc/self/ns/net'), process.env.CARROT_WEB_ORIGINAL_NETNS);
const { publicKey, privateKey } = generateKeyPairSync('ed25519');
prepareDeviceParams(work);
// The candidate requires a complete simulation root even for device-trial.
for (const dir of ['params/d', 'data/state', 'jobs', 'bootstrap', 'tmp']) mkdirSync(join(work, dir), { recursive: true });
copyFileSync(driver, binary);
mkdirSync(trust, { recursive: true });
writeFileSync(join(trust, 'current.pub'), raw(publicKey));
createCheckout(work, repo, catalog);

function deliver(bundle) {
  writeFileSync(join(repo, input), bundle.commit);
  commitAll(repo, 'source ' + bundle.commit);
  deliverArchive(work, repo, bundle, privateKey, preview ? 2 : 1);
  install(true, undefined, preview ? bundle.commit : undefined);
  assert.deepEqual(json(next), { build: bundle.build });
  return git(repo, 'rev-parse', 'HEAD');
}

const oldHead = deliver(a);
const old = release(a.build);
const newer = release(b.build);
await boot(old);
const original = json(stable);
git(repo, 'rm', '-qr', '--', carrot + '/web', carrot + '/web_prebuilt');
const newHead = deliver(b);
assert.deepEqual(json(stable), original);
assert.equal(readlinkSync(current), old);
await boot(newer, b.build);
assert.deepEqual(json(stable), { good: { build: b.build }, previous: { build: a.build } });

if (preview) {
  // A Git rollback must select the requested release even when it also
  // appears in the previous slot. Then return to the newer delivery.
  for (const [head, target] of [[oldHead, a], [newHead, b]]) {
    git(repo, 'switch', '-q', '--detach', head);
    install(true, undefined, target.commit);
    assert.deepEqual(json(next), { build: target.build });
    await boot(release(target.build), target.build);
  }
}

// A reboot without a checkout still runs B. Losing B must select A, not
// the bootstrap copy of A. Restoring the files must not silently retry B.
renameSync(repo, repo + '.offline');
await boot(newer, b.build);
renameSync(newer, newer + '.offline');
await boot(old);
assert.deepEqual(json(stable), original);
renameSync(newer + '.offline', newer);
renameSync(repo + '.offline', repo);
for (const head of [oldHead, newHead]) {
  git(repo, 'switch', '-q', '--detach', head);
  install(true);
  assert.ok(!present(next), 'unexpected replay after rollback to ' + a.build);
  await boot(old);
  assert.deepEqual(json(attempted), { build: b.build });
  assert.deepEqual(json(stable), original);
}
console.log('Upgrade and offline rollback passed:', a.build, '->', b.build, '->', a.build);
