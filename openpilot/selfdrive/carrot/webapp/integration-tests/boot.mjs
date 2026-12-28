// Runs only under boot.sh. Use real staged binaries and static assets. The
// harness supplies pre-admission receipts and inputs, never performs rollback.
import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { hash } from 'node:crypto';
import { once } from 'node:events';
import {
  chmodSync, copyFileSync, cpSync, existsSync, mkdirSync, readFileSync, readlinkSync,
  renameSync, unlinkSync, writeFileSync,
} from 'node:fs';
import { basename, dirname, join, resolve } from 'node:path';
import { createInterface } from 'node:readline';
import { setTimeout as delay } from 'node:timers/promises';
import { programs } from '../deploy/abi.mjs';
import { checkAccess } from './boot-client.mjs';
import { exerciseDevice } from './device-boot.mjs';
import { exerciseOffline } from './offline.mjs';

const [bundle, work] = process.argv.slice(2);
assert.equal(work, process.env.CARROT_WEB_TRIAL);
assert.match(work, /^\/tmp\/cw-test-[A-Za-z0-9]{8}$/);
assert.notEqual(readlinkSync('/proc/self/ns/net'), process.env.CARROT_WEB_ORIGINAL_NETNS);
const local = path => join(work, path);
const address = '192.0.2.10';
const base = 'http://' + address + ':7000';
const catalog = resolve('../../carrot_settings.json');
const current = local('current-7000');
const next = local('next-7000.json');
const pending = local('trying-7000.json');
const interrupted = local('interrupted-7000');
const stable = local('stable-7000.json');
const boot = resolve('deploy/trial');
const release = build => local('releases/7000/' + build);
const read = file => readFileSync(file, 'utf8');
const put = (file, text) => writeFileSync(file, text, { mode: 0o600 });

for (const dir of ['admitted', 'bootstrap/admitted', 'params/d', 'data/state', 'jobs', 'releases/7000']) {
  mkdirSync(local(dir), { recursive: true });
}
put(local('params/.lock'), '');
put(local('params/d/ShowCustomBrightness'), '37');
put(local('carrot_settings.json'), readFileSync(catalog));
copyFileSync(join(bundle, 'carrot-web'), process.env.CARROT_WEB_BOOTSTRAP);
function stage(source) {
  const bytes = readFileSync(join(source, 'manifest.json'));
  const { build_id, files_sha256 } = JSON.parse(bytes);
  cpSync(source, release(build_id), { recursive: true });
  for (const file of Object.keys(files_sha256)) {
    const path = join(release(build_id), file);
    assert.equal(hash('sha256', readFileSync(path)), files_sha256[file]);
    if (!programs.includes(file)) chmodSync(path, 0o600);
  }
  put(local('admitted/' + build_id), hash('sha256', bytes));
  put(local('admitted/' + build_id + '.json'), readFileSync(catalog));
  return build_id;
}
const candidate = stage(bundle);
const baseline = stage(join(dirname(bundle), basename(bundle).replace('-candidate-', '-baseline-')));
assert.notEqual(baseline, candidate);
const sha = JSON.parse(read(join(bundle, 'manifest.json'))).openpilot_commit;
put(local('checkout'), sha);

// Keep the first-boot recovery copy outside ordinary version cleanup.
const rescue = local('bootstrap/7000');
cpSync(release(baseline), rescue, { recursive: true });
for (const suffix of ['', '.json']) {
  copyFileSync(local('admitted/' + baseline + suffix), local('bootstrap/admitted/' + baseline + suffix));
}
put(local('bootstrap/selection.json'), JSON.stringify({ build: baseline, address }));

const publisher = spawn(resolve('out/native/publisher'), [], { cwd: work, stdio: ['pipe', 'pipe', 'inherit'] });
const lines = createInterface({ input: publisher.stdout });
const reply = async command => {
  const result = once(lines, 'line', { signal: AbortSignal.timeout(3000) });
  if (command) publisher.stdin.write(command + '\n');
  return (await result)[0].trim();
};
const select = (build, brightness = false, host = address) => put(next, JSON.stringify({ build, address: host, brightness }));
const exited = p => p.exitCode !== null || p.signalCode !== null;
const outcome = p => exited(p) ? [p.exitCode, p.signalCode] : once(p, 'exit', { signal: AbortSignal.timeout(6000) });
const children = pid => read('/proc/' + pid + '/task/' + pid + '/children').trim().split(/\s+/).filter(Boolean).map(Number);
const exe = pid => readlinkSync('/proc/' + pid + '/exe');

async function until(message, predicate) {
  const end = performance.now() + 15000;
  let last;
  do {
    try {
      const value = await predicate();
      if (value) return value;
    } catch (e) {
      last = e;
    }
    await delay(40);
  } while (performance.now() < end);
  throw new Error(message, { cause: last });
}

function launch(mode) {
  const options = { stdio: ['ignore', 'inherit', 'inherit'] };
  if (mode === 'external') {
    const owner = spawn('bash', [join(boot, 'carrot_web_watchdog.sh'), work],
      { stdio: ['ignore', 'pipe', 'inherit'] });
    createInterface({ input: owner.stdout }).on('line', line => {
      const accepted = line.match(/^trial child verified (\d+)$/);
      if (accepted) owner.verified = Number(accepted[1]);
    });
    return owner;
  }
  // This is the same import + main contract as the manager. Import alone must not serve.
  return spawn('python3', ['-I', '-B', '-c',
    'import sys; sys.path.insert(0, sys.argv[1]); import carrot_server; carrot_server.main()', boot], options);
}

async function ready(owner, build, mode, brightness = false) {
  const dir = build ? release(build) : rescue;
  await until('not ready: ' + (build ?? 'bootstrap'), async () => {
    assert.ok(!exited(owner));
    if (existsSync(pending) || existsSync(next)) return false;
    assert.equal(readlinkSync(current), dir);
    if (build) assert.deepEqual(JSON.parse(read(stable)).good, { build, address });
    else assert.equal(existsSync(stable), false);
    assert.equal(exe(owner.pid), join(dir, 'carrot-web'));
    const server = mode === 'external' ? children(owner.pid)[0] : owner.pid;
    assert.equal(exe(server), exe(owner.pid));
    if (mode === 'external') {
      assert.equal(owner.verified, server);
      assert.equal(Number(read(local('watch.pid'))), owner.pid);
      assert.equal(readlinkSync('/proc/' + server + '/fd/0'), '/dev/null');
    }
    assert.equal(exe(children(server)[0]), join(dir, 'carrot-collector'));
    const r = await fetch(base + '/api/v1/health', { signal: AbortSignal.timeout(500) });
    if ((await r.json()).server_build_id !== (build ?? baseline)) return false;
    const caps = await fetch(base + '/api/v1/capabilities', { signal: AbortSignal.timeout(500) });
    return (await caps.json()).supported_features.includes('update_setting') === brightness;
  });
  assert.equal(await reply('slots'), '1 1 1 1 1 1 1 1 1');
  assert.equal(spawnSync('flock', ['-n', local('watch.lock'), 'true']).status, 1);
}

async function cycle(mode, build, brightness = false, run) {
  const owner = launch(mode);
  try {
    await ready(owner, build, mode, brightness);
    if (run) await run(owner);
  } finally {
    if (!exited(owner)) owner.kill('SIGTERM');
    await outcome(owner);
  }
  await until('reader slots were not released', async () => await reply('slots') === '0 0 0 0 0 0 0 0 0');
  assert.equal(spawnSync('flock', ['-n', local('watch.lock'), 'true']).status, 0);
}

async function exercise() {
  // No verified version yet. A damaged UI must not be admitted even if the server can start.
  const intro = join(release(candidate), 'static/intro.html');
  const html = readFileSync(intro);
  unlinkSync(intro);
  select(candidate);
  await cycle('external', null);
  put(intro, html);

  // Manager initialization can still hold the checkout lock. Web startup must
  // not wait for it or inherit its description in the long-running processes.
  process.env.CARROT_REPO_LOCK_PATH = local('repo.lock');
  const parent = spawn('flock', ['--no-fork', process.env.CARROT_REPO_LOCK_PATH,
    'sh', '-c', 'echo locked; exec cat >/dev/null']);
  assert.equal((await once(parent.stdout, 'data'))[0].toString().trim(), 'locked');
  select(baseline);
  await cycle('manager', baseline, false, async () => {
    const other = launch('external');
    assert.deepEqual(await outcome(other), [0, null]);
    await checkAccess(base, baseline, false);
    assert.equal(spawnSync('flock', ['-n', process.env.CARROT_REPO_LOCK_PATH, 'true']).status, 1);
    parent.stdin.end();
    assert.deepEqual(await outcome(parent), [0, null]);
    assert.equal(spawnSync('flock', ['-n', process.env.CARROT_REPO_LOCK_PATH, 'true']).status, 0);
  });

  // Delay the checkout source on either side of exec. Stop the actual
  // owner after it consumed the request, before it can promote the candidate.
  for (const switched of [false, true]) {
    const checkout = local('checkout');
    unlinkSync(checkout);
    assert.equal(spawnSync('mkfifo', [checkout]).status, 0);
    select(candidate);
    // A start that was cut short is tried twice more, then given up.
    for (const starts of [0, 1, 2]) {
      const owner = launch('external');
      try {
        await until('request was not consumed', () => existsSync(pending) &&
          (starts ? existsSync(interrupted) && read(interrupted).length === starts : !existsSync(interrupted)));
        if (switched) {
          // Release the selector. The replacement owner must re-check the source.
          const writer = spawn('sh', ['-c', 'printf %s "$1" > "$2"', 'boot-test', sha, checkout]);
          assert.deepEqual(await outcome(writer), [0, null]);
          await until('link was not switched', () => readlinkSync(current) === release(candidate));
        }
        assert.equal(readlinkSync(current), release(switched ? candidate : baseline));
        assert.equal(JSON.parse(read(stable)).good.build, baseline);
      } finally {
        owner.kill('SIGKILL');
        assert.deepEqual(await outcome(owner), [null, 'SIGKILL']);
      }
    }
    unlinkSync(checkout);
    put(checkout, sha);
    await cycle('external', baseline);
    assert.equal(existsSync(interrupted), false);
  }
  console.log('Boot: first fallback, manager exec, exclusive owner, interrupted link changes passed');

  put(local('checkout'), 'unknown');
  select(candidate);
  await cycle('external', baseline);
  put(local('checkout'), sha);
  put(local('carrot_settings.json'), '{}');
  select(candidate);
  await cycle('manager', baseline);
  put(local('carrot_settings.json'), readFileSync(catalog));
  select(candidate, false, '192.0.2.11'); // valid subnet, deliberately unassigned
  await cycle('external', baseline);
  console.log('Boot: checkout, settings and listener failures returned to the verified release');

  select(candidate);
  await cycle('external', candidate, false, async owner => {
    const other = launch('manager');
    assert.deepEqual(await outcome(other), [0, null]);
    await checkAccess(base, candidate, false);
    // A pull may replace the checkout while the accepted server still runs.
    put(local('checkout'), 'next checkout');
    const first = children(owner.pid)[0];
    process.kill(first, 'SIGKILL');
    await until('child was not replaced', () => children(owner.pid).some(pid => pid !== first));
    await ready(owner, candidate, 'external');
    put(local('checkout'), sha);
    process.kill(children(owner.pid)[0], 'SIGKILL');
    await ready(owner, baseline, 'external');
    await checkAccess(base, baseline, false);
  });
  console.log('Boot: repeated child loss replaced watchdog, server, collector and active link');

  select(candidate, true);
  await cycle('manager', candidate, true, () => checkAccess(base, candidate, true));
  assert.equal(read(local('params/d/ShowCustomBrightness')), '37');
  // The write grant is never saved in the reboot or rollback record.
  await cycle('external', candidate, false, () => checkAccess(base, candidate, false));
  console.log('Boot: one package, single display setting and restoration to read-only passed');

  await cycle('external', candidate, false, async owner => {
    const pid = children(owner.pid)[0];
    owner.kill('SIGKILL');
    assert.deepEqual(await outcome(owner), [null, 'SIGKILL']);
    await until('orphaned web server', () => !existsSync('/proc/' + pid) ||
      read('/proc/' + pid + '/stat').includes(') Z '));
  });
  await cycle('manager', candidate);
  console.log('Boot: abrupt supervisor loss released child, readers and lock');

  // Lose both confirmed releases, then repair the files without submitting
  // another activation. Reboot must keep the recovery copy.
  for (const build of [candidate, baseline]) renameSync(release(build), release(build) + '.held');
  await cycle('manager', null);
  for (const build of [candidate, baseline]) renameSync(release(build) + '.held', release(build));
  assert.equal(existsSync(stable), false);
  await cycle('external', null);
  console.log('Boot: discarded failed releases were not silently promoted on reboot');
}

try {
  assert.equal(await reply(), 'ready');
  await exercise();
  await exerciseDevice({ work, candidate, baseline, catalog, address, reply });
  renameSync(local('data/carrot'), local('data/unsigned-fixture'));
  await exerciseOffline({ work, bundle, address, catalog });
} finally {
  publisher.stdin.end();
}
assert.deepEqual(await outcome(publisher), [0, null]);
