import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { existsSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { stageHandoff } from '../deploy/handoff.mjs';
import { digest } from '../deploy/inputs.mjs';

test('legacy Git Pull can jump directly to the offline handoff for this build', t => {
  const temp = mkdtempSync(join(tmpdir(), 'carrot-handoff-'));
  t.after(() => rmSync(temp, { recursive: true, force: true }));
  const root = join(temp, 'carrot');
  const arch = { x64: 'x86_64', arm64: 'aarch64' }[process.arch];
  const archive = join(process.env.RUNNER_TEMP ?? 'out', 'carrot-web-' + arch + '.tar.gz');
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
  execFileSync('/usr/bin/python3', ['-B', 'integration-tests/legacy-pull.py', root, rendered], { stdio: 'inherit' });
  if (arch === 'x86_64') {
    execFileSync(process.execPath, ['web/scripts/handoff-browser.mjs', rendered], { stdio: 'inherit' });
  }
});
