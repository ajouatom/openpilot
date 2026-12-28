import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { lstatSync, readFileSync, readdirSync } from 'node:fs';
import { join } from 'node:path';
import test from 'node:test';
import { abiFile, images, matchAbi, nativeAbi, programs, systemImage } from '../deploy/abi.mjs';
import { digest, nativeInputs, sourceGroups } from '../deploy/inputs.mjs';
import { checkCereal } from '../schemas/cereal.mjs';

const dir = process.env.CARROT_WEB_TEST_PACKAGE;
const manifest = JSON.parse(readFileSync(join(dir, 'manifest.json')));
const arch = { x64: 'x86_64', arm64: 'aarch64' }[process.arch];

test('native archive contains only the three programs, tokens, handoff and device pages for this build', () => {
  const commit = execFileSync('git', ['rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
  assert.equal(manifest.kind, 'native-read-only');
  assert.equal(manifest.arch, arch);
  assert.equal(manifest.openpilot_commit, commit);
  assert.equal(manifest.build_id, commit + '-' + arch + '-candidate');
  assert.equal(manifest.server_build_id, manifest.build_id);
  const files = {};
  for (const name of readdirSync(dir, { recursive: true })) {
    const path = join(dir, name);
    const stat = lstatSync(path);
    if (stat.isDirectory() || name === 'manifest.json') continue;
    assert.ok(stat.isFile());
    assert.match(name, /^(?:carrot-web|carrot-collector|carrot-vision|handoff\.html|tokens\.css|tokens\.manifest\.json|static\/.+)$/);
    files[name] = digest(path);
  }
  assert.deepEqual(files, manifest.files_sha256);
  for (const name of [...programs, 'handoff.html', 'static/index.html', 'static/intro.html', 'static/recovery.html', 'tokens.css', 'tokens.manifest.json']) {
    assert.ok(files[name], name);
  }
  assert.equal(files['handoff.html'], digest('web/apps/web/dist-handoff/index.html'));
  assert.deepEqual(manifest.abi, nativeAbi(dir, arch));
  assert.deepEqual(manifest.cereal, checkCereal());
  assert.deepEqual(manifest.native_sha256, nativeInputs().native_sha256);
});

test('workflow tracks sources, language metadata, schema imports and both target images', () => {
  const groups = sourceGroups();
  assert.deepEqual(manifest.source_groups_sha256, groups);
  for (const pattern of ['openpilot/selfdrive/carrot/webapp/**', 'openpilot/selfdrive/carrot/vision/**', 'openpilot/selfdrive/ui/translations/languages.json',
    'openpilot/common/**', 'openpilot/selfdrive/carrot_settings.json', 'openpilot/selfdrive/modeld/model_library.py',
    'openpilot/cereal/**', 'msgq_repo/**', 'opendbc_repo/opendbc/car/**/*.capnp', 'uv.lock',
    ...images.map(name => 'openpilot/system/hardware/tici/' + name + '.json')]) {
    assert.ok(groups[pattern], pattern);
  }
  assert.equal(manifest.inputs_sha256[abiFile], digest(abiFile));
});

test('ABI check rejects absent libraries and unknown symbol versions even on a PC runner', () => {
  const profiles = JSON.parse(readFileSync(abiFile));
  for (const name of images) {
    const target = profiles[name];
    assert.equal(target.system_sha256, systemImage(name).hash_raw);
    assert.throws(() => matchAbi({ 'unavailable.so': [] }, target), /unsupported dependency/);
    assert.throws(() => matchAbi({ 'libc.so.6': ['GLIBC_UNKNOWN'] }, target), /GLIBC_UNKNOWN/);
  }
});
