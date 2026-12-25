// Exercise both deployed executables together, without a runtime Python or build environment.
import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, lstatSync, mkdirSync, readdirSync, readFileSync, renameSync, writeFileSync } from 'node:fs';
import { basename, join, resolve } from 'node:path';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';

const [bundle, cwd] = process.argv.slice(2);
assert.equal(process.platform, 'linux');
assert.equal(existsSync('/TICI'), false);
assert.match(cwd, /^\/tmp\/cw-test-[a-zA-Z0-9]{8}$/);
const prefix = basename(cwd);
const queue = '/dev/shm/msgq_' + prefix;
for (const dir of [cwd, queue]) {
  const stat = lstatSync(dir);
  assert.ok(stat.isDirectory() && stat.uid === process.getuid() && !(stat.mode & 0o077));
  assert.deepEqual(readdirSync(dir), []);
}
const env = { PATH: '/nonexistent', OPENPILOT_PREFIX: prefix, SIMULATION: '1' };
const binary = join(bundle, 'carrot-web');
const manifest = JSON.parse(readFileSync(join(bundle, 'manifest.json')));
const args = ['candidate', '--port', '0', '--settings', resolve('../../carrot_settings.json')];
const timeout = 5000;
const brightness = 'ShowCustomBrightness';

// The read-only host must keep both the active operation and the previous result intact.
const examples = JSON.parse(readFileSync('schemas/fixtures/jobs.json')).jobs;
// The ledger never holds the Git detail, it is derived from the receipt.
const jobs = examples.filter(row => ['running', 'succeeded'].includes(row.status)).map(({ git, ...row }) => ({
  ...row, job_id: 'job-' + row.job_id.padStart(32, '0'), request_id: row.job_id,
}));
assert.deepEqual(jobs.map(row => row.status), ['running', 'succeeded']);
for (const dir of ['params/d', 'data/state', 'jobs']) mkdirSync(join(cwd, dir), { recursive: true });
writeFileSync(join(cwd, 'params/.lock'), '');
writeFileSync(join(cwd, 'params/d', brightness), '37');
writeFileSync(join(cwd, 'data/state/web_settings.json'), JSON.stringify({ web_language: 'ko' }));
writeFileSync(join(cwd, 'jobs/jobs-v1.json'), JSON.stringify({
  entries: jobs.map(job => ({ key: Number(job.request_id), initially_cancelable: job.cancelable, job })),
  retired: [],
}));

// Include directories so creating and then deleting a temporary file is observable.
function snapshot() {
  return readdirSync(cwd, { recursive: true }).sort().map(name => {
    const file = join(cwd, name);
    const meta = lstatSync(file, { bigint: true });
    return [name, meta.ino, meta.ctimeNs, meta.isFile() && readFileSync(file)];
  });
}
const before = snapshot();

function rejected(environment) {
  const result = spawnSync(binary, args, { cwd, env: environment, timeout, encoding: 'utf8' });
  assert.ifError(result.error);
  assert.equal(result.status, 1, result.stderr);
  assert.equal(result.stdout, '');
  assert.deepEqual(snapshot(), before);
}

async function verify(base, send, command) {
  async function api(path, method = 'GET', body) {
    const response = await fetch(base + '/api/v1/' + path, {
      method, redirect: 'error', headers: { Origin: base, 'Content-Type': 'application/json' },
      body: JSON.stringify(body), signal: AbortSignal.timeout(timeout),
    });
    assert.equal(response.status, method === 'GET' ? 200 : 503, method + ' ' + path);
    const result = await response.json();
    if (method !== 'GET') assert.equal(result.code, 'UNAVAILABLE');
    return result;
  }

  const caps = await api('capabilities');
  assert.equal(caps.server_build_id, manifest.server_build_id);
  assert.equal((await api('health')).server_build_id, manifest.build_id);
  assert.equal(caps.protocol_version, manifest.protocol_version);
  for (const [route, name] of [['/settings', 'index.html'], ['/intro', 'intro.html']]) {
    const page = await fetch(base + route, { redirect: 'error', signal: AbortSignal.timeout(timeout) });
    assert.equal(page.status, 200);
    assert.deepEqual(Buffer.from(await page.arrayBuffer()), readFileSync(join(bundle, 'static', name)));
  }
  const features = new Set(caps.supported_features);
  for (const name of ['settings_snapshot', 'list_jobs', 'read_preferences']) assert.ok(features.has(name), name);
  for (const name of ['update_setting', 'update_preferences', 'cancel_job', 'clear_finished_jobs', 'submit_update']) {
    assert.equal(features.has(name), false, name);
  }
  const settings = await api('settings/snapshot');
  assert.equal(settings.values[brightness], 37);
  assert.deepEqual(Object.keys(settings.versions ?? {}), []);
  assert.equal((await api('web-settings')).web_language, 'ko');
  assert.deepEqual(await api('jobs'), { jobs });
  await api('settings/value', 'PATCH', { name: brightness, value: 42, expected_version: 'old' });
  await api('web-settings', 'PATCH', { web_language: 'en' });
  await api('jobs/' + jobs[0].job_id + '/cancel', 'POST');
  await api('jobs/finished', 'DELETE');
  assert.deepEqual(await api('jobs'), { jobs });

  const runtime = async () => (await api('system/status')).runtime;
  assert.equal((await runtime()).state, 'unavailable');
  for (const sample of ['invalid', command]) {
    await send(sample);
    const deadline = performance.now() + timeout;
    const state = sample === 'invalid' ? 'invalid' : 'live';
    let current = await runtime();
    while (current.state !== state && performance.now() < deadline) {
      await delay(20);
      current = await runtime();
    }
    assert.equal(current.state, state);
    assert.equal(current.memory_usage_percent, { invalid: null, live: 68, zero: 0 }[sample]);
    if (state === 'live') assert.equal(current.cpu_temp_c, 51.5);
  }
}

async function exercise(send, command) {
  const host = spawn(binary, args, { cwd, env, stdio: ['ignore', 'pipe', 'inherit'] });
  const output = createInterface({ input: host.stdout });
  try {
    const [line] = await once(output, 'line', { signal: AbortSignal.timeout(timeout) });
    assert.match(line, /^listening http:\/\/127\.0\.0\.1:\d+$/);
    assert.equal(await send('slots'), '1 1 1 1 1 1 1 1 1 1 1 1 1');
    await verify(line.slice('listening '.length), send, command);
  } finally {
    output.close();
    if (host.exitCode === null && host.signalCode === null) {
      const done = once(host, 'exit', { signal: AbortSignal.timeout(timeout) });
      host.kill('SIGTERM');
      await done;
    }
  }
  assert.equal(host.exitCode, 0);
  assert.equal(await send('slots'), '0 0 0 0 0 0 0 0 0 0 0 0 0');
  assert.deepEqual(snapshot(), before);
}

const publisher = spawn(resolve('out/native/publisher'), [], { cwd, env, stdio: ['pipe', 'pipe', 'inherit'] });
const lines = createInterface({ input: publisher.stdout });
async function send(command) {
  const reply = once(lines, 'line', { signal: AbortSignal.timeout(timeout) });
  if (command) publisher.stdin.write(command + '\n');
  return (await reply)[0].trim();
}
try {
  assert.equal(await send(), 'ready');
  rejected({ ...env, SIMULATION: undefined });
  // A failure on the last endpoint must unwind earlier subscriptions without creating a queue.
  const last = join(queue, 'accelerometer');
  renameSync(last, last + '.held');
  rejected(env);
  assert.equal(existsSync(last), false);
  renameSync(last + '.held', last);
  assert.equal(await send('slots'), '0 0 0 0 0 0 0 0 0 0 0 0 0');
  await exercise(send, 'live');
  await exercise(send, 'zero');
} finally {
  publisher.stdin.end();
}
assert.deepEqual(await once(publisher, 'exit', { signal: AbortSignal.timeout(timeout) }), [0, null]);
console.log('Candidate passed on ' + process.arch + ': isolated subscription, read-only state, shutdown and restart');
