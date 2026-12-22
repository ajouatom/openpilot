// Package only tested build outputs. This unsigned archive cannot activate a device release.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { copyFileSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { stageStatic } from './static.mjs';

const binary = process.argv[2] ?? 'target/release/carrot-web';
const elf = readFileSync(binary);
assert.equal(elf.subarray(0, 6).toString('hex'), '7f454c460201', 'expected a 64-bit little-endian ELF');
const arch = new Map([[62, 'x86_64'], [183, 'aarch64']]).get(elf.readUInt16LE(18));
assert.ok(arch, 'unsupported ELF architecture');

const git = (...args) => execFileSync('git', args, { encoding: 'utf8' }).trim();
const commit = git('rev-parse', 'HEAD');
const buildId = process.env.CARROT_WEB_BUILD_ID ?? 'local';
if (process.env.GITHUB_ACTIONS) {
  assert.equal(commit, process.env.GITHUB_SHA);
  assert.equal(buildId, `${commit}-${arch}`);
}

const digest = path => createHash('sha256').update(readFileSync(path)).digest('hex');
const tokens = 'web/packages/tokens/dist';
const tokenManifest = JSON.parse(readFileSync(join(tokens, 'tokens.manifest.json'), 'utf8'));
const css = tokenManifest.outputs.find(item => item.file === 'dist/tokens.css');
assert.equal(css.sha256, digest(join(tokens, 'tokens.css')), 'stale token stylesheet');

const base = process.env.RUNNER_TEMP ?? 'out';
const out = join(base, `carrot-web-${arch}`);
mkdirSync(base, { recursive: true });
mkdirSync(out); // Never mix files from separate runs.
const files = {};
for (const [name, input] of [
  ['carrot-web', binary],
  ['tokens.css', join(tokens, 'tokens.css')],
  ['tokens.manifest.json', join(tokens, 'tokens.manifest.json')],
]) {
  const dest = join(out, name);
  mkdirSync(dirname(dest), { recursive: true });
  copyFileSync(input, dest);
  files[name] = digest(dest);
}

for (const name of stageStatic(out)) files[name] = digest(join(out, name));

const contract = 'schemas/openapi.json';
const spec = JSON.parse(readFileSync(contract, 'utf8'));
const inputs = ['Cargo.lock', 'rust-toolchain.toml', 'web/pnpm-lock.yaml', 'web/pnpm-workspace.yaml', 'web/package.json', 'web/.node-version', contract];
const manifest = {
  kind: 'preflight',
  build_id: buildId,
  server_build_id: buildId,
  protocol_version: Number(spec.info.version.split('.')[0]),
  api_version: spec.info.version,
  openpilot_commit: commit,
  arch,
  token_rule: tokenManifest.ruleVersion,
  inputs_sha256: {
    ...Object.fromEntries(inputs.map(path => [path, digest(path)])),
    'carrot_settings.json': digest('../../carrot_settings.json'),
    'car.capnp': digest('../../../../opendbc_repo/opendbc/car/car.capnp'),
    'big_model_catalog.py': digest('../../../common/big_model_catalog.py'),
    'model_library.py': digest('../../modeld/model_library.py'),
    'params_keys.h': digest('../../../common/params_keys.h'),
    'log.capnp': digest('../../../cereal/log.capnp'),
  },
  files_sha256: files,
};
writeFileSync(join(out, 'manifest.json'), JSON.stringify(manifest, null, 2) + '\n');
