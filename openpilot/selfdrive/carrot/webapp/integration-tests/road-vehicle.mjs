// A vehicle for the road video check: the real server, which starts a camera program
// that fails on request. Runs on Linux, one JSON command and answer a line.
//   node road-vehicle.mjs <stream_host>       with sample_vision beside it
// CARROT_SAMPLE_VIDEO=<file> shows that recording instead of the test picture, and
// CARROT_SAMPLE_VALUES=<file> its values (see sample_vision.rs).
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';
import { stageStatic } from '../deploy/static.mjs';
import { encodeFile, encodeRoad } from './road-pictures.mjs';

const dir = mkdtempSync(join(tmpdir(), 'carrot-road-'));
const { CARROT_SAMPLE_VIDEO: video, CARROT_SAMPLE_VALUES: values } = process.env;
const size = [964, 604];
let host;
let port;

const read = (folder, name) => {
  try { return readFileSync(join(dir, folder, name), 'utf8'); } catch { return null; }
};
const mark = (name, on) => on ? writeFileSync(join(dir, 'vision', name), '') : rmSync(join(dir, 'vision', name), { force: true });
function pid(camera) {
  const id = Number(read('vision', camera + '.pid'));
  try { return id && process.kill(id, 0) ? id : 0; } catch { return 0; }
}

async function startHost() {
  for (const name of ['capture.sock', 'navi.sock', 'feeds.sock', 'road.sock', 'cabin.sock']) rmSync(join(dir, name), { force: true });
  host = spawn(join(dir, 'stream_host'), port ? [port] : [], { cwd: dir, stdio: ['ignore', 'pipe', 'inherit'] });
  const [line] = await once(createInterface({ input: host.stdout }), 'line', { signal: AbortSignal.timeout(10000) });
  port = new URL(line).port;
  return line;
}

async function stopHost() {
  if (!host) return;
  const exit = once(host, 'exit');
  host.kill();
  await exit;
}

const commands = {
  param: (name, value) => writeFileSync(join(dir, 'params/d', name), value),
  read: name => read('params/d', name),
  // Scene numbers follow the clock of the device, 20 a second.
  frame: () => Math.floor(Number(readFileSync('/proc/uptime', 'utf8').split(' ')[0]) * 20),
  demand: () => Number(pid('road') > 0),
  driver: () => Number(pid('driver') > 0),
  orders: (camera = 'road') => (read('vision', camera + '.orders') ?? '').split('\n').filter(Boolean),
  camera: on => mark('no-camera', !on),
  encoder: on => mark('no-encoder', !on),
  mute: on => mark('mute', on),
  ignition: (on = true) => mark('ignition', on),
  damage: pictures => writeFileSync(join(dir, 'vision/damage'), String(pictures)),
  loseCollector() {
    const id = pid('road');
    assert.ok(id, 'no camera program is running');
    process.kill(id, 'SIGKILL');
  },
  async restartHost(pause) {
    await stopHost();
    await delay(pause);
    return startHost();
  },
};

try {
  for (const name of ['params/d', 'data/state', 'vision']) mkdirSync(join(dir, name), { recursive: true });
  writeFileSync(join(dir, 'params/.lock'), '');
  const pictures = video ? encodeFile(video, ...size) : encodeRoad(...size, 6);
  for (const name of ['road', 'driver']) writeFileSync(join(dir, 'vision', name + '.h264'), pictures);
  writeFileSync(join(dir, 'vision/size'), size.join(' '));
  if (values) copyFileSync(values, join(dir, 'vision/road.values'));
  stageStatic(dir);
  copyFileSync(process.argv[2], join(dir, 'stream_host'));
  copyFileSync(join(dirname(process.argv[2]), 'sample_vision'), join(dir, 'carrot-vision'));
  console.log(await startHost());
  for await (const line of createInterface({ input: process.stdin })) {
    const [name, ...args] = JSON.parse(line);
    assert.ok(name in commands, name);
    console.log(JSON.stringify(await commands[name](...args) ?? null));
  }
} finally {
  await stopHost();
  rmSync(dir, { recursive: true, force: true });
}
