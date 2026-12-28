// Compare ELF requirements to the two pinned AGNOS system images, never to the runner's version number.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';

export const images = ['agnos-tici', 'agnos'];
export const loader = { x86_64: '/lib64/ld-linux-x86-64.so.2', aarch64: '/lib/ld-linux-aarch64.so.1' };
export const abiFile = 'schemas/agnos.lock.json';

export function systemImage(name) {
  const parts = JSON.parse(readFileSync('../../../system/hardware/tici/' + name + '.json'));
  return parts.find(p => p.name === 'system');
}

export function elf(path) {
  const data = readFileSync(path);
  assert.equal(data.subarray(0, 6).toString('hex'), '7f454c460201', 'expected a little-endian ELF64');
  const arch = new Map([[62, 'x86_64'], [183, 'aarch64']]).get(data.readUInt16LE(18));
  assert.ok(arch, 'unsupported architecture');
  return arch;
}

export function requirements(path, arch) {
  assert.equal(elf(path), arch);
  const info = execFileSync('readelf', ['-WldV', path], { encoding: 'utf8', env: { ...process.env, LC_ALL: 'C' } });
  assert.equal(info.match(/Requesting program interpreter: ([^\]]+)/)?.[1], loader[arch]);
  assert.doesNotMatch(info, /\((?:RUNPATH|RPATH)\)/);
  const needed = Object.fromEntries([...info.matchAll(/\(NEEDED\).*?\[([^\]]+)\]/g)].map(m => [m[1], []]));
  const versions = info.split('Version needs section')[1];
  assert.ok(versions && needed['libc.so.6'], 'missing dynamic ABI information');
  for (const part of versions.split(/File: /).slice(1)) {
    const library = part.split(/\s/)[0];
    assert.ok(needed[library], library);
    for (const [, value] of part.matchAll(/Name: (\S+)/g)) {
      assert.notEqual(value, 'GLIBC_PRIVATE');
      needed[library].push(value);
    }
  }
  assert.ok(needed['libc.so.6'].length);
  return needed;
}

export function matchAbi(needed, target) {
  for (const [file, versions] of Object.entries(needed)) {
    const lib = target.libraries[file];
    assert.ok(lib, 'unsupported dependency ' + file);
    for (const version of versions) assert.ok(lib.versions.includes(version), file + ' requires ' + version);
  }
}

export const programs = ['carrot-web', 'carrot-collector', 'carrot-vision'];

export function nativeAbi(dir, arch) {
  const needs = Object.fromEntries(programs
    .map(file => [file, requirements(join(dir, file), arch)]));
  const targets = {};
  if (arch === 'aarch64') {
    const lock = JSON.parse(readFileSync(abiFile));
    for (const name of images) {
      const target = lock[name];
      // Not agnos.json: this branch pins 19.8 there, but a C4 may already run the locked 20.8.
      assert.equal(target.interpreter, loader[arch]);
      for (const needed of Object.values(needs)) matchAbi(needed, target);
      targets[target.version] = target.system_sha256;
    }
  }
  return { interpreter: loader[arch], programs: needs, targets };
}
