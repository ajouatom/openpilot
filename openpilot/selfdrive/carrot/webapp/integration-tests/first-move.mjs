// Runs under boot.sh: the first start after a legacy Git Pull, then after one more.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync } from 'node:fs';
import { join } from 'node:path';
import { prepareDeviceParams } from './device-boot.mjs';
import { carrot, git, json, offlineHost, present } from './offline-host.mjs';

const [checkout, work] = process.argv.slice(2);
const arch = { x64: 'x86_64', arm64: 'aarch64' }[process.arch];
const payload = join(checkout, carrot, 'web_prebuilt', arch);
const { openpilot_commit: commit, build_id: build } = json(join(payload, 'package/manifest.json'));

async function check(base, expected) {
  const get = async path => {
    const response = await fetch(base + path, { signal: AbortSignal.timeout(5000) });
    assert.equal(response.status, 200, path);
    return response;
  };
  const caps = await (await get('/api/v1/capabilities')).json();
  assert.equal(caps.server_build_id, expected);
  for (const name of ['update_setting', 'submit_update']) assert.ok(caps.supported_features.includes(name), name);
  assert.match(await (await get('/settings')).text(), /<title>CarrotPilot<\/title>/);
  const { items } = await (await get('/api/v1/settings/snapshot')).json();
  assert.ok(items.AddedLater, 'a setting that came after the delivery');
}

const { root, repo, normal, next, stable, binary, install, boot } = offlineHost(work, '192.0.2.10', build, check);
prepareDeviceParams(work);
for (const dir of ['params/d', 'data/state', 'jobs', 'bootstrap', 'tmp']) mkdirSync(join(work, dir), { recursive: true });
mkdirSync(root, { recursive: true });
copyFileSync(join(payload, 'package/carrot-web'), binary);
execFileSync('cp', ['-a', checkout, repo]);
const latest = git(repo, 'rev-parse', 'HEAD');

git(repo, 'switch', '-q', '--detach', latest + '~1');
install(true, undefined, commit);
assert.deepEqual(json(next), { build });
await boot(normal);

git(repo, 'switch', '-q', '--detach', latest);
install(true, undefined, commit);
assert.ok(!present(next));
await boot(normal);
assert.deepEqual(json(stable), { good: { build }, previous: null });
console.log('First move: one legacy pull, later commits, a new setting and a second pull passed');
