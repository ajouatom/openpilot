// Stage either a loopback preflight or a native read-only candidate. Neither activates a device.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { abiFile, elf, nativeAbi } from './abi.mjs';
import { digest, nativeInputs, sourceGroups } from './inputs.mjs';
import { checkCereal } from '../schemas/cereal.mjs';
import { copyFileSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { stageStatic } from './static.mjs';

const baseline = process.argv[2] === '--baseline';
const candidate = baseline || process.argv[2] === '--candidate';
const release = join(process.env.CARGO_TARGET_DIR ?? 'target', 'release');
const binary = (!candidate && process.argv[2]) || join(release, 'carrot-web');
const arch = elf(binary);
const suffix = baseline ? '-baseline' : candidate ? '-candidate' : '';
const label = 'carrot-web' + suffix;

const git = (...args) => execFileSync('git', args, { encoding: 'utf8' }).trim();
const commit = git('rev-parse', 'HEAD');
const buildId = process.env.CARROT_WEB_BUILD_ID ?? 'local';
if (process.env.GITHUB_ACTIONS) {
  assert.equal(commit, process.env.GITHUB_SHA);
  assert.equal(buildId, `${commit}-${arch}${suffix}`);
}

const tokens = 'web/packages/tokens/dist';
const tokenManifest = JSON.parse(readFileSync(join(tokens, 'tokens.manifest.json'), 'utf8'));
const css = tokenManifest.outputs.find(item => item.file === 'dist/tokens.css');
assert.equal(css.sha256, digest(join(tokens, 'tokens.css')), 'stale token stylesheet');

const base = process.env.RUNNER_TEMP ?? 'out';
const out = join(base, `${label}-${arch}`);
mkdirSync(base, { recursive: true });
mkdirSync(out); // Never mix files from separate runs.
const files = {};
for (const [name, input] of [
  ['carrot-web', binary],
  ...(candidate ? [
    ['carrot-collector', join(release, 'carrot-collector')],
    ['carrot-vision', join(process.env.CARGO_TARGET_DIR ?? '../vision/target', 'release/carrot-vision')],
    // The old server needs this file before reboot. Never expose it from static/.
    ['handoff.html', 'web/apps/web/dist-handoff/index.html'],
  ] : []),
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
  kind: candidate ? 'native-read-only' : 'preflight',
  ...(candidate && {
    cereal: checkCereal(),
    abi: nativeAbi(out, arch),
    ...nativeInputs(),
  }),
  source_groups_sha256: sourceGroups(),
  build_id: buildId,
  server_build_id: buildId,
  protocol_version: Number(spec.info.version.split('.')[0]),
  api_version: spec.info.version,
  openpilot_commit: commit,
  arch,
  token_rule: tokenManifest.ruleVersion,
  inputs_sha256: {
    ...Object.fromEntries(inputs.map(path => [path, digest(path)])),
    'languages.json': digest('../../ui/translations/languages.json'),
    'schemas/cereal.lock.json': digest('schemas/cereal.lock.json'),
    [abiFile]: digest(abiFile),
    'uv.lock': digest('../../../../uv.lock'),
    'carrot_settings.json': digest('../../carrot_settings.json'),
    'car.capnp': digest('../../../../opendbc_repo/opendbc/car/car.capnp'),
    ...Object.fromEntries(['carrot-server/src/egpu_library.rs', 'jetlink/src/jetson_pick.rs', 'usbgpu/src/library.rs']
      .map(path => [path, digest('../../../../rust/crates/' + path)])),
    'params_keys.h': digest('../../../common/params_keys.h'),
    'log.capnp': digest('../../../cereal/log.capnp'),
  },
  files_sha256: files,
};
writeFileSync(join(out, 'manifest.json'), JSON.stringify(manifest, null, 2) + '\n');
