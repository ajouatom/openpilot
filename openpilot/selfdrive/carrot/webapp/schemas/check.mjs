// Run from webapp in the activated Linux build environment.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';

const root = resolve('../../../..');
const cereal = 'openpilot/cereal';
const car = 'opendbc_repo/opendbc/car';
const header = 'crates/cereal-bridge/native/cw_shim.h';
const digest = path => createHash('sha256').update(readFileSync(path)).digest('hex');
const run = (cmd, ...args) => execFileSync(cmd, args, { encoding: 'utf8' }).trim();
const json = data => JSON.stringify(data, null, 2) + '\n';
const schemas = {};
for (const name of [`${cereal}/log.capnp`, `${cereal}/deprecated.capnp`, `${cereal}/custom.capnp`,
  `${car}/car.capnp`, `${car}/include/c++.capnp`]) {
  const file = join(root, name);
  const imports = [...readFileSync(file, 'utf8').matchAll(/\bimport\s+"([^"]+)"/g)].map(m => m[1]);
  schemas[name] = { sha256: digest(file), imports };
}
const abi = readFileSync(header, 'utf8').match(/^#define CW_SHIM_ABI_VERSION (\d+)$/m);
assert.ok(abi, 'missing shim ABI version');
const inputs = {
  abi: Number(abi[1]), header_sha256: digest(header),
  services_sha256: digest(join(root, cereal, 'services.py')), schemas,
};
const lock = 'schemas/cereal.lock.json';
if (process.argv[2] === '--write') {
  writeFileSync(lock, json(inputs));
} else {
  assert.deepEqual(inputs, JSON.parse(readFileSync(lock)), 'review schema and bridge changes before updating the lock');
  const commit = run('git', 'rev-parse', 'HEAD');
  if (process.env.GITHUB_ACTIONS) assert.equal(commit, process.env.GITHUB_SHA);
  const args = ['-p', 'cereal-bridge', '--locked'];
  const events = run('cargo', 'build', ...args, '--examples', '--message-format=json')
    .split('\n').map(line => JSON.parse(line));
  const generated = events.find(x => x.reason === 'build-script-executed' && x.package_id.includes('cereal-bridge')).out_dir;
  const example = name => events.find(x => x.reason === 'compiler-artifact' && x.target.name === name).executable;
  const libs = run('python3', '-c', 'import capnproto; print(capnproto.LIB_DIR)');
  const outputs = {
    spike: digest(example('spike')), collector: digest(example('collector')),
    replay: digest(join(root, 'openpilot/tools/replay/replay')),
  };
  for (const file of ['car_capnp.rs', 'log_capnp.rs', 'deprecated_capnp.rs', 'custom_capnp.rs', 'libcw_shim.a']) {
    outputs[file] = digest(join(generated, file));
  }
  for (const file of ['msgq_repo/libmsgq.a', `${cereal}/libcereal.a`, `${cereal}/libsocketmaster.a`, `${cereal}/services.h`]) {
    outputs[file] = digest(join(root, file));
  }
  for (const file of ['libcapnp.a', 'libkj.a']) outputs[file] = digest(join(libs, file));
  const manifest = {
    kind: 'pc-bridge-test', openpilot_commit: commit, arch: run('uname', '-m'), inputs,
    toolchain: {
      rustc: run('rustc', '-V'), capnp: run('capnp', '--version'),
      cxx: run(process.env.CXX || 'c++', '--version').split('\n')[0],
      dependencies: run('cargo', 'tree', ...args, '--prefix', 'none', '--depth', '1').split('\n').slice(1),
    },
    cargo_lock_sha256: digest('Cargo.lock'), uv_lock_sha256: digest(join(root, 'uv.lock')),
    outputs_sha256: outputs,
  };
  mkdirSync('out', { recursive: true });
  writeFileSync('out/native-manifest.json', json(manifest));
}
