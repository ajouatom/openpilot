// Run from webapp: node schemas/record-agnos.mjs DIR containing the unsparsed
// agnos-tici.img and agnos.img. No image mount, device connection or target execution.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { createReadStream, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { basename, join } from 'node:path';
import { abiFile, elf, images, loader, systemImage } from '../deploy/abi.mjs';

process.env.LC_ALL = 'C';
const out = mkdtempSync(join(tmpdir(), 'cw-abi-'));
const lock = {};
try {
  for (const name of images) {
    const image = join(process.argv[2], name + '.img');
    const hash = createHash('sha256');
    for await (const chunk of createReadStream(image)) hash.update(chunk);
    const expected = systemImage(name).hash_raw;
    assert.equal(hash.digest('hex'), expected);
    const inspect = command => execFileSync('debugfs', ['-R', command, image],
      { encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'] }).trim();
    const interpreter = loader.aarch64;
    assert.match(inspect('stat /lib'), /Fast link dest: "usr\/lib"/);
    assert.ok(inspect('stat ' + interpreter.replace('/lib/', '/usr/lib/')).includes('aarch64-linux-gnu/' + basename(interpreter)));
    const libraries = {};
    for (const file of [basename(interpreter), 'libc.so.6', 'libgcc_s.so.1', 'libm.so.6']) {
      const path = join(out, name + '-' + file);
      inspect('dump /usr/lib/aarch64-linux-gnu/' + file + ' ' + path);
      assert.equal(elf(path), 'aarch64');
      const text = execFileSync('readelf', ['-WdV', path], { encoding: 'utf8' });
      assert.equal(text.match(/\(SONAME\).*?\[([^\]]+)\]/)?.[1], file);
      const definitions = text.split('Version definition section')[1].split('Version needs section')[0];
      const versions = [...definitions.matchAll(/Name: (\S+)/g)].map(m => m[1]).filter(v => v !== file && v !== 'GLIBC_PRIVATE');
      assert.ok(versions.length);
      libraries[file] = { sha256: createHash('sha256').update(readFileSync(path)).digest('hex'), versions };
    }
    lock[name] = { version: inspect('cat /VERSION'), system_sha256: expected, interpreter, libraries };
  }
  writeFileSync(abiFile, JSON.stringify(lock, null, 2) + '\n');
} finally {
  rmSync(out, { recursive: true });
}
