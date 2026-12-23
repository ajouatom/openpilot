import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { brotliCompressSync, constants, gzipSync } from 'node:zlib';
import { deviceApps, inspectOutput } from '../web/scripts/outputs.mjs';
import { compressible, verifyVariant } from './compression.mjs';

// Stage several isolated hosts per test run. Avoid Brotli's slow quality 11 default.
const brotli = { params: { [constants.BROTLI_PARAM_QUALITY]: 5 } };

// Package and browser tests share the same layout beside the executable.
export function stageStatic(out) {
  const assets = new Map([
    ['licenses/Pretendard-OFL.txt', fileURLToPath(new URL('../web/packages/brand/fonts/OFL.txt', import.meta.url))],
    ['licenses/replay.txt', fileURLToPath(new URL('../web/apps/web/public/licenses/replay.txt', import.meta.url))],
    ['licenses/terminal.txt', fileURLToPath(new URL('../web/apps/web/public/licenses/terminal.txt', import.meta.url))],
    ['licenses/backup.txt', fileURLToPath(new URL('../web/apps/web/public/licenses/backup.txt', import.meta.url))],
  ]);
  for (const app of deviceApps) {
    for (const [name, path] of inspectOutput(app, 'device')) {
      const dest = name === 'index.html' && app === 'intro' ? 'intro.html' : name;
      if (assets.has(dest)) assert.ok(readFileSync(assets.get(dest)).equals(readFileSync(path)), dest);
      assets.set(dest, path);
    }
  }
  const files = [];
  for (const [name, source] of assets) {
    const path = 'static/' + name;
    const dest = join(out, path);
    const original = readFileSync(source);
    mkdirSync(dirname(dest), { recursive: true });
    writeFileSync(dest, original);
    files.push(path);
    if (!compressible.test(path)) continue;
    for (const [suffix, bytes] of [['.gz', gzipSync(original)], ['.br', brotliCompressSync(original, brotli)]]) {
      if (bytes.length >= original.length) continue;
      verifyVariant(path + suffix, original, bytes);
      writeFileSync(dest + suffix, bytes);
      files.push(path + suffix);
    }
  }
  return files;
}
