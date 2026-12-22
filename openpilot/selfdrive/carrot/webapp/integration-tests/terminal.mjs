import assert from 'node:assert/strict';
import { once } from 'node:events';
import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { setTimeout as wait } from 'node:timers/promises';

const status = 'terminal/status';
const stream = '/api/v1/terminal/stream';

async function until(label, check) {
  for (let i = 0; i < 200; i++) {
    const result = await check();
    if (result) return result;
    await wait(25);
  }
  assert.fail('Timed out waiting for ' + label);
}

async function attach(base, cols, rows) {
  const socket = new WebSocket(base.replace('http:', 'ws:') + stream, { headers: { Origin: base } });
  const frames = [];
  const output = [];
  socket.binaryType = 'arraybuffer';
  socket.onmessage = ({ data }) => {
    if (typeof data === 'string') frames.push(JSON.parse(data));
    else output.push(Buffer.from(data));
  };
  await once(socket, 'open', { signal: AbortSignal.timeout(5000) });
  const control = message => socket.send(JSON.stringify(message));
  const frame = type => until(type, () => frames.find(message => message.type === type));
  const text = pattern => until(pattern, () => Buffer.concat(output).toString().match(pattern));
  control({ type: 'attach', cols, rows });
  const ready = await frame('ready');
  const [, pid] = await text(/fixture pid=(\d+)\r?\n/);
  return {
    pid: Number(pid), ready, frame, text, control, socket,
    line: value => socket.send(Buffer.from(value + '\r')),
  };
}

function reaped(pid) {
  assert.throws(() => process.kill(pid, 0), { code: 'ESRCH' });
}

export async function verifyTerminal(root, host) {
  const folder = join(root, 'terminal');
  mkdirSync(folder);
  await host('read', async api => {
    const { supported_features: features } = await api('capabilities');
    assert.ok(!features.includes('terminal_status') && !features.includes('terminal_stream'));
    await api(status, 'GET', undefined, 503);
  });

  let last;
  await host('full', async (api, base) => {
    const { supported_features: features } = await api('capabilities');
    assert.ok(features.includes('terminal_status') && features.includes('terminal_stream'));
    for (const headers of [{}, { Origin: 'http://other.invalid' }]) {
      const response = await fetch(base + stream, { headers, signal: AbortSignal.timeout(5000) });
      assert.equal(response.status, 403);
    }
    const idle = await api(status);
    assert.equal(idle.alive, false);
    assert.equal(idle.clients, 0);
    assert.equal(idle.history_bytes, 0);

    const first = await attach(base, 90, 24);
    assert.equal(first.ready.cols, 90);
    assert.equal(first.ready.rows, 24);
    first.line('size');
    await first.text(/size=90x24/);
    first.line('한글');
    await first.text(/echo=한글/);
    first.line('defer');
    await first.text(/waiting/);
    first.socket.close();
    await until('detach', async () => (await api(status)).clients === 0);
    const detached = await api(status);
    assert.equal(detached.alive, true);
    assert.ok(detached.history_bytes > 0);
    writeFileSync(join(folder, 'release'), '');
    await until('background output', async () => (await api(status)).history_bytes > detached.history_bytes);

    const resumed = await attach(base, 90, 24);
    assert.equal(resumed.pid, first.pid);
    await resumed.text(/echo=한글[\s\S]*output while detached/);
    const second = await attach(base, 90, 24);
    assert.equal(second.pid, first.pid);
    assert.equal((await api(status)).clients, 2);
    second.control({ type: 'resize', cols: 117, rows: 36 });
    for (const tab of [resumed, second]) {
      const resized = await tab.frame('resize');
      assert.equal(resized.cols, 117);
      assert.equal(resized.rows, 36);
    }
    resumed.line('size');
    await second.text(/size=117x36/);
    second.line('second tab');
    await resumed.text(/echo=second tab/);
    const live = await api(status);
    assert.equal(live.cols, 117);
    assert.equal(live.rows, 36);

    second.control({ type: 'end' });
    await Promise.all([resumed.frame('exit'), second.frame('exit')]);
    await until('session end', async () => !(await api(status)).alive);
    reaped(first.pid);
    const fresh = await attach(base, 80, 25);
    assert.notEqual(fresh.pid, first.pid);
    fresh.line('exit');
    await fresh.frame('exit');
    await until('process exit', async () => !(await api(status)).alive);
    reaped(fresh.pid);

    // Leave an active socket and child for the host's graceful shutdown.
    last = await attach(base, 80, 25);
  });
  reaped(last.pid);
  await until('server disconnect', () => last.socket.readyState === WebSocket.CLOSED);
  console.log('Terminal host passed, shared PTY, detached history, resize, exit and shutdown');
}
