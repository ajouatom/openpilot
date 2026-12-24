// Prepare a fresh delivery tree from an already built candidate. This is not
// device admission: production must verify provenance before trusting the archive.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { hash } from 'node:crypto';
import { copyFileSync, mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { digest } from './inputs.mjs';

export function stageHandoff(root, archive, { arch, commit, sha256 }) {
  assert.match(arch, /^(aarch64|x86_64)$/);
  assert.match(commit, /^[a-f0-9]{40}$/);
  assert.equal(digest(archive), sha256, 'wrong handoff archive');
  // Read only the two known members. No installation or execution on the host.
  const member = name => execFileSync('tar', ['-xOzf', archive, './' + name]);
  const manifest = JSON.parse(member('manifest.json'));
  assert.equal(manifest.kind, 'native-read-only');
  assert.equal(manifest.arch, arch);
  assert.equal(manifest.openpilot_commit, commit);
  assert.equal(manifest.build_id, commit + '-' + arch + '-candidate');
  const html = member('handoff.html');
  assert.equal(hash('sha256', html), manifest.files_sha256['handoff.html'], 'wrong handoff page');

  // Never overlay a checkout or reuse the remains of a failed staging attempt.
  mkdirSync(root);
  const web = join(root, 'web');
  const payload = join(root, 'web_prebuilt', arch);
  mkdirSync(join(web, 'generated'), { recursive: true });
  mkdirSync(payload, { recursive: true });
  writeFileSync(join(web, 'index.html'), html);
  writeFileSync(join(web, 'generated/asset-manifest.json'), '{"schemaVersion":1,"assets":[]}\n');
  writeFileSync(join(web, '.gitattributes'), 'index.html text eol=lf\ngenerated/asset-manifest.json text eol=lf\n');
  writeFileSync(join(payload, '.gitattributes'), '*.tar.gz -text -filter -diff -merge\n');
  const copy = join(payload, 'carrot-web.tar.gz');
  copyFileSync(archive, copy);
  assert.equal(digest(copy), sha256, 'incomplete handoff copy');
}
