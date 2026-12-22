import assert from 'node:assert/strict';
import { copyFileSync, mkdirSync, readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { deviceApps, inspectOutput } from '../web/scripts/outputs.mjs';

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
    const dest = join(out, 'static', name);
    mkdirSync(dirname(dest), { recursive: true });
    copyFileSync(source, dest);
    files.push('static/' + name);
  }
  return files;
}
