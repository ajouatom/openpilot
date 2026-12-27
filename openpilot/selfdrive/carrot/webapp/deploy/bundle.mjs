// Turn the checked candidate directory into the tree that a device installs.
// The runner builds and packs in one job, so there is no archive to attest.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdtempSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { digest } from './inputs.mjs';
import { stageOffline, treeDigest } from './offline.mjs';

const [candidate, root] = process.argv.slice(2);
assert.ok(candidate && root, 'usage: node deploy/bundle.mjs CANDIDATE NEW_ROOT');
const repo = resolve(import.meta.dirname, '../../../../..');
const commit = execFileSync('git', ['rev-parse', 'HEAD'], { cwd: repo, encoding: 'utf8' }).trim();
const archive = join(mkdtempSync(join(tmpdir(), 'carrot-bundle-')), 'carrot-web.tar.gz');
execFileSync('tar', ['-C', resolve(candidate), '-czf', archive, '.']);
console.log(stageOffline(resolve(root), archive, {
  arch: 'aarch64', commit, sha256: digest(archive), tree: treeDigest(repo), format: 2,
}));
