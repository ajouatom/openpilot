#!/usr/bin/env node
// Builds the WebAssembly modules of the drive screen into carrot/vision/out, where vite takes them from.
// A computer without the wasm32 target can bring its own: CARROT_VISION_WASM=<folder with both files>.
import { spawnSync } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync, readdirSync, statSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const vision = fileURLToPath(new URL('../../../vision/', import.meta.url));
const onroad = fileURLToPath(new URL('../../../../ui/onroad_native/', import.meta.url));
const root = fileURLToPath(new URL('../../../../../../', import.meta.url));
const out = join(vision, 'out');
const target = 'wasm32-unknown-unknown';
const modules = ['carrot_vision.wasm', 'carrot_replay.wasm'];

const sources = [
  ...['Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml', 'crates/abi', 'crates/replay', 'crates/web', 'crates/wire'].map(name => join(vision, name)),
  ...['components', 'ingest', 'model', 'raster', 'scene', 'webgl'].map(name => join(onroad, 'crates', name, 'src')),
  join(onroad, 'assets/images'),
  ...['log', 'custom', 'deprecated'].map(name => join(root, 'openpilot/cereal', name + '.capnp')),
  join(root, 'opendbc_repo/opendbc/car/car.capnp'),
];

function newest(path) {
  const info = statSync(path);
  if (!info.isDirectory()) return info.mtimeMs;
  return Math.max(0, ...readdirSync(path).map(name => newest(join(path, name))));
}

function upToDate() {
  const files = modules.map(name => join(out, name));
  return files.every(existsSync) && Math.min(...files.map(newest)) >= Math.max(...sources.map(newest));
}

function take(folder) {
  mkdirSync(out, { recursive: true });
  for (const name of modules) copyFileSync(join(folder, name), join(out, name));
}

const env = {
  ...process.env,
  // The toolchain file names the version. Never let rustup download one in the middle of a web build.
  RUSTUP_AUTO_INSTALL: '0',
  // The names of functions are a tenth of the file. Errors carry their own text.
  CARGO_PROFILE_RELEASE_STRIP: 'symbols',
  CARGO_PROFILE_RELEASE_PANIC: 'abort',
};

function hasTarget() {
  const found = spawnSync('rustc', ['--print', 'target-libdir', '--target', target], { cwd: vision, env, encoding: 'utf8' });
  return found.status === 0 && existsSync(found.stdout.trim());
}

const given = process.env.CARROT_VISION_WASM;
if (given) {
  take(given);
  console.log('Drive screen modules taken from ' + given);
} else if (upToDate()) {
  console.log('Drive screen modules are up to date');
} else if (hasTarget()) {
  const args = ['build', '--release', '--locked', '--lib', '-p', 'web', '-p', 'replay', '--target', target];
  const built = spawnSync('cargo', args, { cwd: vision, env, stdio: 'inherit' });
  if (built.status !== 0) process.exit(built.status ?? 1);
  take(join(process.env.CARGO_TARGET_DIR ?? join(vision, 'target'), target, 'release'));
} else {
  console.error(`The drive screen modules in ${out} are missing or older than their sources, and Rust cannot build them here.
Run "rustup target add ${target}" in ${vision}, or set CARROT_VISION_WASM to a folder with ${modules.join(' and ')}.`);
  process.exit(1);
}
