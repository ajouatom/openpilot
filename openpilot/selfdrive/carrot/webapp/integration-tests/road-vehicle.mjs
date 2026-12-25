// A vehicle for the road video check: the real server, and in place of the collector
// a camera that fails on request. Runs on Linux, one JSON command and answer a line.
//   node road-vehicle.mjs <stream_host>
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { connect } from 'node:net';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';
import { stageStatic } from '../deploy/static.mjs';
import { encodeRoad } from './road-pictures.mjs';

const dir = mkdtempSync(join(tmpdir(), 'carrot-road-'));
const streams = [
  { width: 964, height: 604, pictures: encodeRoad(964, 604, 3), count: 0, on: true },
  { width: 526, height: 330, pictures: encodeRoad(526, 330, 3), count: 0, on: true },
];
let host;
let port;
let collector;
let demand = 0;
// The driver camera has a reader of its own, which also sees the ignition.
const cabin = { width: 964, height: 604, pictures: streams[0].pictures, count: 0, demand: 0 };
let frame = 1000;
let damage = 0;
let running = true;

function connectCollector() {
  const socket = connect(join(dir, 'road.sock'));
  collector = socket;
  socket.on('data', bytes => { demand = bytes.at(-1); });
  socket.on('error', () => {});
  socket.on('close', () => {
    if (collector !== socket) return;
    demand = 0;
    setTimeout(() => { if (running) connectCollector(); }, 200);
  });
}

function connectCabin() {
  const socket = cabin.socket = connect(join(dir, 'cabin.sock'));
  socket.on('data', bytes => { cabin.demand = bytes.at(-1); });
  socket.on('error', () => {});
  socket.on('close', () => {
    cabin.demand = 0;
    setTimeout(() => { if (running) connectCabin(); }, 200);
  });
}

function send(stream, small, socket = collector) {
  const { config, data } = stream.pictures[stream.count % stream.pictures.length];
  const head = Buffer.alloc(14);
  head[0] = small;
  head[1] = Number(config.length > 0);
  head.writeUInt16BE(stream.width, 2);
  head.writeUInt16BE(stream.height, 4);
  head.writeUInt32BE(frame, 6);
  head.writeUInt32BE(stream.count, 10);
  let body = data;
  if (!small && damage) {
    damage--;
    body = Buffer.from(data);
    for (let i = 8; i < body.length; i++) body[i] = 0x55 ^ i & 0x2a;
  }
  const sizes = Buffer.alloc(8);
  sizes.writeUInt32BE(head.length + config.length, 0);
  sizes.writeUInt32BE(body.length, 4);
  socket.write(Buffer.concat([sizes, head, config, body]));
}

// Encoders run whether or not anybody reads. A reader joins in the middle.
const begun = performance.now();
let ticks = 0;
function tick() {
  if (!running) return;
  frame++;
  streams.forEach((stream, small) => {
    if (!stream.on) return;
    if (demand > small) send(stream, small);
    stream.count++;
  });
  if (cabin.demand) send(cabin, 0, cabin.socket);
  cabin.count++;
  setTimeout(tick, Math.max(0, begun + ++ticks * 50 - performance.now()));
}

async function startHost() {
  for (const name of ['capture.sock', 'navi.sock', 'road.sock', 'cabin.sock']) rmSync(join(dir, name), { force: true });
  host = spawn(join(dir, 'stream_host'), ['road', ...port ? [port] : []], { cwd: dir, stdio: ['ignore', 'pipe', 'inherit'] });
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

const param = (name, value) => writeFileSync(join(dir, 'params/d', name), value);
const commands = {
  param,
  read(name) {
    try { return readFileSync(join(dir, 'params/d', name), 'utf8'); } catch { return null; }
  },
  ignition() { cabin.socket.write(Buffer.alloc(8)); },
  frame: () => frame,
  demand: () => demand,
  camera(vision, small) { [streams[0].on, streams[1].on] = [vision, small]; },
  damage(pictures) { damage = pictures; },
  loseCollector() { collector.destroy(); },
  async restartHost(pause) {
    await stopHost();
    await delay(pause);
    return startHost();
  },
};

try {
  mkdirSync(join(dir, 'params/d'), { recursive: true });
  mkdirSync(join(dir, 'data/state'), { recursive: true });
  writeFileSync(join(dir, 'params/.lock'), '');
  stageStatic(dir);
  copyFileSync(process.argv[2], join(dir, 'stream_host'));
  console.log(await startHost());
  connectCollector();
  connectCabin();
  tick();
  for await (const line of createInterface({ input: process.stdin })) {
    const [name, ...args] = JSON.parse(line);
    assert.ok(name in commands, name);
    console.log(JSON.stringify(await commands[name](...args) ?? null));
  }
} finally {
  running = false;
  collector?.destroy();
  cabin.socket?.destroy();
  await stopHost();
  rmSync(dir, { recursive: true, force: true });
}
