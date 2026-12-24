// Run from webapp in the activated Linux build environment.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { digest } from '../deploy/inputs.mjs';
import { checkCereal, inputs, lock } from './cereal.mjs';
import { mkdirSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';

const root = resolve('../../../..');
const cereal = 'openpilot/cereal';
const run = (cmd, ...args) => execFileSync(cmd, args, { encoding: 'utf8' }).trim();
const json = data => JSON.stringify(data, null, 2) + '\n';
if (process.argv[2] === '--write') {
  writeFileSync(lock, json(inputs));
} else {
  checkCereal();
  const commit = run('git', 'rev-parse', 'HEAD');
  if (process.env.GITHUB_ACTIONS) assert.equal(commit, process.env.GITHUB_SHA);
  const args = ['-p', 'cereal-bridge', '--locked'];
  const events = run('cargo', 'build', ...args, '--examples', '--bin', 'carrot-collector', '--message-format=json')
    .split('\n').map(line => JSON.parse(line));
  const generated = events.find(x => x.reason === 'build-script-executed' && x.package_id.includes('cereal-bridge')).out_dir;
  const example = name => events.find(x => x.reason === 'compiler-artifact' && x.target.name === name).executable;
  const libs = run('python3', '-c', 'import capnproto; print(capnproto.LIB_DIR)');
  const outputs = {
    spike: digest(example('spike')), collector: digest(example('carrot-collector')),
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
