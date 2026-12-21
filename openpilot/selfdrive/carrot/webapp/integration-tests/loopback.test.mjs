import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { mkdtempSync, readdirSync, rmdirSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { createInterface } from 'node:readline';
import test from 'node:test';

const windows = process.platform === 'win32';
const binary = resolve('target/release', windows ? 'carrot-web.exe' : 'carrot-web');
const buildId = process.env.CARROT_WEB_BUILD_ID ?? 'local';
const timeout = 5_000;

function expectRejected(cwd, ...args) {
  const result = spawnSync(binary, args, { cwd, timeout, encoding: 'utf8' });
  assert.ifError(result.error);
  assert.equal(result.status, 1, result.stderr);
  assert.equal(result.stdout, '');
}

async function exercise(cwd, port, signal) {
  const child = spawn(binary, ['--port', String(port)], { cwd, stdio: ['ignore', 'pipe', 'inherit'] });
  const lines = createInterface({ input: child.stdout });
  try {
    const [line] = await once(lines, 'line', { signal: AbortSignal.timeout(timeout) });
    assert.match(line, /^listening http:\/\/127\.0\.0\.1:\d+$/);
    const base = new URL(line.slice('listening '.length));
    if (port) assert.equal(Number(base.port), port);
    const request = (path, method = 'GET') => fetch(new URL(path, base), {
      method, redirect: 'error', signal: AbortSignal.timeout(timeout),
    });
    const health = '/api/v1/health';
    const response = await request(health);
    assert.equal(response.status, 200);
    assert.equal(response.headers.get('cache-control'), 'no-store');
    assert.deepEqual(await response.json(), { server_build_id: buildId });
    assert.equal((await request(health, 'POST')).status, 405);
    assert.equal((await request('/api/v1/unknown')).status, 404);
    expectRejected(cwd, '--port', base.port);

    const exit = once(child, 'exit', { signal: AbortSignal.timeout(timeout) });
    assert.ok(child.kill(signal));
    const [code, reason] = await exit;
    // Windows terminates a child directly and cannot validate POSIX signal handling.
    if (!windows) assert.deepEqual([code, reason], [0, null]);
    return Number(base.port);
  } finally {
    lines.close();
    if (child.exitCode === null && !child.signalCode) child.kill('SIGKILL');
  }
}

test('empty state: loopback only, health, exclusive binding, shutdown and restart', async () => {
  const cwd = mkdtempSync(join(tmpdir(), 'carrot-web-'));
  try {
    expectRejected(cwd, '--host', '0.0.0.0');
    expectRejected(cwd, '--port', '65536');
    const port = await exercise(cwd, 0, 'SIGTERM');
    await exercise(cwd, port, 'SIGINT');
    assert.deepEqual(readdirSync(cwd), []);
  } finally {
    rmdirSync(cwd);
  }
});
