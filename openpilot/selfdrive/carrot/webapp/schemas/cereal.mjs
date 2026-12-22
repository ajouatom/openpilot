import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { digest } from '../deploy/inputs.mjs';

const root = resolve('../../../..');
const cereal = 'openpilot/cereal';
const car = 'opendbc_repo/opendbc/car';
const header = 'crates/cereal-bridge/native/cw_shim.h';
const schemas = {};
for (const name of [`${cereal}/log.capnp`, `${cereal}/deprecated.capnp`, `${cereal}/custom.capnp`,
  `${car}/car.capnp`, `${car}/include/c++.capnp`]) {
  const file = join(root, name);
  const imports = [...readFileSync(file, 'utf8').matchAll(/\bimport\s+"([^"]+)"/g)].map(m => m[1]);
  schemas[name] = { sha256: digest(file), imports };
}
const abi = readFileSync(header, 'utf8').match(/^#define CW_SHIM_ABI_VERSION (\d+)$/m);
assert.ok(abi, 'missing shim ABI version');
export const inputs = {
  abi: Number(abi[1]), header_sha256: digest(header),
  services_sha256: digest(join(root, cereal, 'services.py')), schemas,
};
export const lock = 'schemas/cereal.lock.json';

export function checkCereal() {
  assert.deepEqual(inputs, JSON.parse(readFileSync(lock)), 'review schema and bridge changes before updating the lock');
  return inputs;
}
