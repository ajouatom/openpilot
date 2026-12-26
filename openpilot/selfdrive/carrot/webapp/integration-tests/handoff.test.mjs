import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { stageHandoff } from '../deploy/handoff.mjs';
import { digest } from '../deploy/inputs.mjs';
import { stageOffline } from '../deploy/offline.mjs';

const arch = { x64: 'x86_64', arm64: 'aarch64' }[process.arch];
const archive = join(process.env.RUNNER_TEMP ?? 'out', 'carrot-web-' + arch + '.tar.gz');
function pull(root, ...outputs) {
  execFileSync('/usr/bin/python3', ['-B', 'integration-tests/legacy-pull.py', root, ...outputs], { stdio: 'inherit' });
}

test('legacy Git Pull can jump directly to the offline handoff for this build', t => {
  const temp = mkdtempSync(join(tmpdir(), 'carrot-handoff-'));
  t.after(() => rmSync(temp, { recursive: true, force: true }));
  const root = join(temp, 'carrot');
  const commit = execFileSync('git', ['rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
  const expected = { arch, commit, sha256: digest(archive) };
  for (const wrong of [{ arch: arch === 'aarch64' ? 'x86_64' : 'aarch64' },
    { commit: '0'.repeat(40) }, { sha256: '0'.repeat(64) }]) {
    assert.throws(() => stageHandoff(root, archive, { ...expected, ...wrong }), assert.AssertionError);
    assert.ok(!existsSync(root));
  }
  stageHandoff(root, archive, expected);
  assert.equal(digest(join(root, 'web/index.html')), digest('web/apps/web/dist-handoff/index.html'));
  assert.throws(() => stageHandoff(root, archive, expected), { code: 'EEXIST' });
  const rendered = join(temp, 'legacy-response.html');
  pull(root, rendered);
  if (arch === 'x86_64') {
    execFileSync(process.execPath, ['web/scripts/handoff-browser.mjs', rendered], { stdio: 'inherit' });
  }
});

// Everyone on the shared branch moves over with one Git Pull and a reboot, and
// by then the branch has commits that came after the delivery.
test('one legacy Git Pull starts the native web on a branch that has moved on', t => {
  const temp = mkdtempSync(join(tmpdir(), 'carrot-first-move-'));
  t.after(() => rmSync(temp, { recursive: true, force: true }));
  const { openpilot_commit: commit } = JSON.parse(execFileSync('tar', ['-xOzf', archive, './manifest.json']));
  const root = join(temp, 'carrot');
  stageOffline(root, archive, { format: 2, arch, commit, sha256: digest(archive), tree: '0'.repeat(64) });
  const checkout = join(temp, 'openpilot');
  pull(root, join(temp, 'legacy-response.html'), checkout);
  execFileSync('bash', ['integration-tests/boot.sh', '--first-move', checkout], { stdio: 'inherit' });
});
