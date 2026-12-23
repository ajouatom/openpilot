// PC only. The CLI verifies build provenance. A separate approver signs the
// exact bytes of the resulting release.json into its sibling release.sig.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash, hash } from 'node:crypto';
import {
  chmodSync, copyFileSync, lstatSync, mkdirSync, mkdtempSync, readFileSync, rmSync, unlinkSync, writeFileSync,
} from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, isAbsolute, join, resolve } from 'node:path';
import { gunzipSync } from 'node:zlib';
import { compressible, verifyVariant } from './compression.mjs';
import { stageHandoff } from './handoff.mjs';
import { digest } from './inputs.mjs';

const base = 'openpilot/selfdrive/carrot/';
const handoff = new Set(['index.html', '.gitattributes', 'generated/asset-manifest.json'].map(name => base + 'web/' + name));
const git = (repo, ...args) => execFileSync('git', ['--no-replace-objects', ...args], {
  cwd: repo, maxBuffer: 64 * 1024 * 1024,
});

export function treeDigest(repo, revision = 'HEAD') {
  const records = git(repo, 'ls-tree', '-r', '-z', '--full-tree', revision);
  const tree = createHash('sha256');
  for (let start = 0; start < records.length;) {
    const end = records.indexOf(0, start);
    const tab = records.indexOf(9, start);
    assert.ok(tab > start && tab < end, 'malformed Git tree');
    // Only compare ASCII paths. Hash original bytes, including the trailing NUL.
    const path = records.toString('latin1', tab + 1, end);
    if (!path.startsWith(base + 'web_prebuilt/') && !handoff.has(path)) tree.update(records.subarray(start, end + 1));
    start = end + 1;
  }
  return tree.digest('hex');
}

const programs = ['carrot-web', 'carrot-collector'];
const required = [
  ...programs, 'tokens.css', 'tokens.manifest.json', 'handoff.html', 'static/index.html', 'static/intro.html',
  'static/licenses/Pretendard-OFL.txt', 'static/licenses/backup.txt', 'static/licenses/replay.txt', 'static/licenses/terminal.txt',
];
const folders = ['.', './static', './static/assets', './static/licenses', './static/support', './static/support/assets'];
const guest = 'static/support/guest.html';
const asset = /^static\/(?:support\/)?assets\/[\w.-]+\.(?:js|css|svg|png|woff2)$/;

function checkArchive(archive) {
  const stat = lstatSync(archive);
  assert.ok(stat.isFile() && stat.size <= 64 * 1024 * 1024, 'invalid or oversized archive');
}

function inventory(archive, sha256) {
  checkArchive(archive);
  const compressed = readFileSync(archive);
  assert.equal(hash('sha256', compressed), sha256, 'wrong candidate archive');
  const tar = gunzipSync(compressed, { maxOutputLength: 128 * 1024 * 1024 });
  // Ask the standard tar reader only for offsets in this bounded buffer.
  // Never extract archive paths, permissions, hard links or symlinks.
  const index = execFileSync(process.platform === 'win32' ? 'python' : 'python3', ['-I', '-c', `
import json, sys, tarfile
entries = []
with tarfile.open(fileobj=sys.stdin.buffer, mode='r|') as archive:
    for item in archive:
        if len(entries) >= 1024 or item.sparse is not None or item.type not in (b'0', b'\\0', b'5'):
            raise ValueError('unsupported candidate archive entry')
        entries.append([item.name, item.isdir(), item.offset_data, item.size])
json.dump(entries, sys.stdout)
`], { input: tar });
  const files = new Map();
  const variants = new Map();
  const seen = new Set();
  for (const [path, directory, offset, size] of JSON.parse(index)) {
    assert.ok(!seen.has(path), 'duplicate candidate entry');
    seen.add(path);
    if (directory) {
      assert.ok(folders.includes(path) && size === 0, 'unexpected candidate directory');
      continue;
    }
    const name = path.slice(2);
    const original = name.replace(/\.(?:gz|br)$/, '');
    if (original !== name) {
      assert.match(original, compressible, 'unexpected candidate encoding');
      variants.set(name, original);
    }
    assert.ok(path.startsWith('./') && (name === 'manifest.json' || required.includes(name) || name === guest || asset.test(original)),
      'unexpected candidate file');
    assert.ok(size >= 0 && offset + size <= tar.length, 'truncated candidate');
    files.set(name, tar.subarray(offset, offset + size));
  }
  for (const name of ['manifest.json', ...required]) assert.ok(files.has(name), 'missing ' + name);
  if ([...seen].some(path => path.startsWith('./static/support/'))) assert.ok(files.has(guest), 'missing guest page');
  const manifest = JSON.parse(files.get('manifest.json'));
  assert.equal(manifest.server_build_id, manifest.build_id, 'wrong server build');
  const expected = manifest.files_sha256;
  assert.equal(Object.keys(expected).length, files.size - 1, 'incomplete candidate inventory');
  for (const [name, bytes] of files) {
    if (name !== 'manifest.json') assert.equal(hash('sha256', bytes), expected[name], 'wrong digest for ' + name);
  }
  for (const [name, original] of variants) verifyVariant(name, files.get(original), files.get(name));
  return files;
}

function sourceTree(repo, commit) {
  assert.ok(isAbsolute(repo), 'expected absolute source checkout');
  assert.equal(git(repo, 'rev-parse', '--show-prefix').toString(), '\n', 'expected repository root');
  assert.equal(git(repo, 'status', '--porcelain=v1', '-z', '--untracked-files=normal', '--ignore-submodules=none').length,
    0, 'source checkout is dirty');
  const head = git(repo, 'rev-parse', 'HEAD').toString().trim();
  assert.equal(head, commit, 'wrong source checkout');
  return treeDigest(repo, head);
}

// Only assemble bytes here. The CLI verifies the provenance and binds the
// source checkout. The isolated rehearsal supplies a synthetic Git tree.
export function stageOffline(root, archive, { arch, commit, sha256, tree, format = 1 }) {
  assert.ok(format === 1 || format === 2);
  assert.match(tree, /^[a-f0-9]{64}$/);
  const files = inventory(archive, sha256);
  stageHandoff(root, archive, { arch, commit, sha256 });
  assert.equal(digest(join(root, 'web/index.html')), hash('sha256', files.get('handoff.html')));
  const payload = resolve(root, 'web_prebuilt', arch);
  unlinkSync(join(payload, 'carrot-web.tar.gz'));
  writeFileSync(join(payload, '.gitattributes'), '* -text -eol -filter -ident -working-tree-encoding -diff -merge -export-subst\n');
  for (const [name, bytes] of files) {
    const dest = join(payload, 'package', name);
    mkdirSync(dirname(dest), { recursive: true });
    writeFileSync(dest, bytes, { flag: 'wx' });
    chmodSync(dest, programs.includes(name) ? 0o755 : 0o644);
  }
  if (format === 2) {
    writeFileSync(join(payload, 'build-id'), commit + '\n', { flag: 'wx' });
    writeFileSync(join(payload, 'selector.sha256'), hash('sha256', files.get('carrot-web')) + '\n', { flag: 'wx' });
  }
  const release = join(payload, 'release.json');
  writeFileSync(release, JSON.stringify({
    format, arch, source: commit, manifest_sha256: hash('sha256', files.get('manifest.json')),
    tree_sha256: tree, archive_sha256: sha256,
  }) + '\n', { flag: 'wx' });
  return release;
}

if (import.meta.main) {
  const args = process.argv.slice(2);
  const format = args[0] === '--device' ? 2 : 1;
  if (format === 2) args.shift();
  assert.equal(args.length, 9, 'usage: node deploy/offline.mjs [--device] NEW_ROOT CHECKOUT ARCHIVE BUNDLE OWNER/REPO FULL_REF COMMIT ARCH SHA256');
  const [root, checkout, archive, bundle, project, ref, commit, arch, sha256] = args;
  assert.match(project, /^[\w.-]+\/[\w.-]+$/);
  assert.match(ref, /^refs\/(heads|tags)\/.+$/);
  assert.match(arch, /^(aarch64|x86_64)$/);
  assert.match(commit, /^[a-f0-9]{40}$/);
  assert.match(sha256, /^[a-f0-9]{64}$/);
  const repo = resolve(checkout);
  checkArchive(archive);
  // Verify and stage the same private copy even if the download is replaced.
  const temp = mkdtempSync(join(tmpdir(), 'carrot-offline-'));
  try {
    const copy = join(temp, 'carrot-web-' + arch + '.tar.gz');
    copyFileSync(archive, copy);
    execFileSync('gh', ['attestation', 'verify', copy, '--bundle', resolve(bundle), '--repo', project,
      '--source-digest', commit, '--source-ref', ref, '--signer-workflow', project + '/.github/workflows/carrot-web.yaml',
      '--deny-self-hosted-runners'], { stdio: ['ignore', 'inherit', 'inherit'] });
    console.log(stageOffline(root, copy, { format, arch, commit, sha256, tree: sourceTree(repo, commit) }));
  } finally {
    rmSync(temp, { recursive: true, force: true });
  }
}
