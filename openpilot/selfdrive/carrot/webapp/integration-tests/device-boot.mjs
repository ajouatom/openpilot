// Invoked by boot.mjs in its private Linux namespace, after the V06 owner exits.
import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import {
  copyFileSync, cpSync, existsSync, lstatSync, mkdirSync, readFileSync, readlinkSync,
  symlinkSync, writeFileSync,
} from 'node:fs';
import { join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { checkAccess } from './boot-client.mjs';
import { exercisePreview } from './device-preview.mjs';

const read = path => readFileSync(path, 'utf8');
const put = (path, data) => writeFileSync(path, data, { mode: 0o600 });
const exe = pid => readlinkSync('/proc/' + pid + '/exe');
const children = pid => read('/proc/' + pid + '/task/' + pid + '/children').trim().split(/\s+/).filter(Boolean);

export function prepareDeviceParams(work) {
  const params = join(work, 'data/params');
  const values = join(params, '.tmp_ABC123');
  mkdirSync(values, { recursive: true });
  symlinkSync(values, join(params, 'd'));
  put(join(params, '.lock'), '');
  put(join(values, 'ShowCustomBrightness'), '37');
  return { params, values };
}

export async function exerciseDevice({ work, candidate, baseline, catalog, address, reply }) {
  assert.equal(work, process.env.CARROT_WEB_TRIAL);
  assert.match(work, /^\/tmp\/cw-test-[A-Za-z0-9]{8}$/);
  const root = join(work, 'data/carrot');
  const { params, values } = prepareDeviceParams(work);
  const bootstrap = join(root, 'bootstrap/7000');
  const release = build => join(root, 'releases/7000', build);
  const next = join(root, 'next-7000.json');
  const pending = join(root, 'trying-7000.json');
  const stable = join(root, 'stable-7000.json');
  const current = join(root, 'current-7000');
  const select = fields => put(next, JSON.stringify({ build: candidate, ...fields }));
  for (const path of [join(root, 'state'), join(root, 'jobs'), join(root, 'bootstrap/admitted')]) {
    mkdirSync(path, { recursive: true });
  }
  put(join(root, 'checkout'), candidate.slice(0, 40));
  put(join(root, 'carrot_settings.json'), readFileSync(catalog));
  for (const path of ['releases/7000', 'admitted']) cpSync(join(work, path), join(root, path), { recursive: true });
  cpSync(release(baseline), bootstrap, { recursive: true });
  const receipt = join(root, 'bootstrap/admitted', baseline);
  for (const suffix of ['', '.json']) copyFileSync(join(root, 'admitted', baseline + suffix), receipt + suffix);
  put(join(root, 'bootstrap/selection.json'), JSON.stringify({ build: baseline }));
  assert.equal(existsSync(join(root, 'legacy')), false);

  // Include directory changes (temporary files too) and in-place writes.
  const ledger = join(root, 'jobs/jobs-v1.json');
  put(ledger, '{'); // An unreadable ledger must neither block recovery nor be repaired.
  const protectedPaths = [ledger, params, join(params, 'd'), join(params, '.lock'), values,
    join(values, 'ShowCustomBrightness'), join(root, 'state'), join(root, 'jobs')];
  const timestamps = () => protectedPaths.map(path => lstatSync(path, { bigint: true }).ctimeNs);
  const initial = timestamps();
  const lock = () => spawnSync('flock', ['-n', join(work, 'watch.lock'), 'true']).status;
  const binary = join(work, 'bootstrap/carrot-web');
  const args = (mode, ip) => ['device-trial', ip, mode];
  const runOnce = (mode, ip = address) => spawnSync(binary, args(mode, ip), {
    cwd: work, stdio: 'inherit', timeout: 6000, killSignal: 'SIGKILL',
  });

  async function launch(mode, dir, ip, inspect, live = false) {
    const base = 'http://' + ip + ':7000';
    const build = dir === bootstrap ? baseline : candidate;
    const owner = spawn(binary, args(mode, ip), { cwd: work, stdio: 'inherit' });
    const exited = once(owner, 'exit');
    let limit, stopped;
    try {
      const deadline = performance.now() + 15000;
      for (;;) {
        assert.equal(owner.exitCode ?? owner.signalCode, null, mode + ' exited during boot');
        assert.ok(performance.now() < deadline, mode + ' did not start ' + dir);
        const committed = !existsSync(next) && !existsSync(pending) && existsSync(stable) === (dir !== bootstrap);
        if (committed && existsSync(current) && readlinkSync(current) === dir) {
          const health = await fetch(base + '/api/v1/health', { signal: AbortSignal.timeout(500) }).catch(() => null);
          if (health?.ok && (await health.json()).server_build_id === build) break;
        }
        await delay(40);
      }
      if (dir !== bootstrap) assert.deepEqual(JSON.parse(read(stable)).good, { build });
      assert.equal(exe(owner.pid), join(dir, 'carrot-web'));
      let server = owner.pid;
      if (mode === 'external') {
        assert.equal(Number(read(join(work, 'watch.pid'))), owner.pid);
        const pids = children(owner.pid);
        assert.equal(pids.length, 1);
        server = pids[0];
        assert.equal(exe(server), exe(owner.pid));
      }
      assert.equal(lock(), 1);
      if (inspect) ({ limit } = await inspect(base, server, owner.pid) ?? {});
      if (!live) {
        assert.deepEqual(children(server), []);
        assert.equal(await reply('slots'), '0 0 0 0 0 0 0 0 0 0 0 0 0');
      }
    } finally {
      stopped = performance.now();
      owner.kill('SIGTERM');
      const timer = setTimeout(() => owner.kill('SIGKILL'), 6000);
      await exited.finally(() => clearTimeout(timer));
    }
    assert.equal(owner.exitCode, 0);
    if (limit) assert.ok(performance.now() - stopped < limit, 'slow shutdown');
    assert.equal(lock(), 0);
  }

  async function cycle(mode, dir, inspect = false, ip = address) {
    const build = dir === bootstrap ? baseline : candidate;
    await launch(mode, dir, ip, inspect && (async base => {
      assert.equal(runOnce(mode === 'external' ? 'manager' : 'external', ip).status, 0);
      await checkAccess(base, build, false);
    }));
    assert.deepEqual(timestamps(), initial);
  }

  // Damage the new UI and the ordinary baseline's admission independently.
  const intro = join(release(candidate), 'static/intro.html');
  const page = readFileSync(intro);
  put(intro, 'broken');
  put(join(root, 'admitted', baseline), 'broken');
  select();
  await cycle('external', bootstrap, true);
  put(intro, page);
  copyFileSync(receipt, join(root, 'admitted', baseline));
  await cycle('manager', bootstrap);
  for (const extra of [{ brightness: true }, { address }]) {
    select(extra);
    await cycle('manager', bootstrap);
  }

  select();
  const unassigned = runOnce('external', '192.0.2.11');
  assert.ok(unassigned.status > 0);
  assert.ok(existsSync(next) && !existsSync(pending));
  await cycle('manager', release(candidate), true);
  await cycle('external', release(candidate), true, '192.0.2.12');
  const confirmed = read(stable);
  const admitted = read(receipt);
  put(intro, 'broken');
  put(receipt, 'broken');
  select();
  const failed = runOnce('external');
  assert.ifError(failed.error);
  assert.equal(failed.signal, null);
  assert.ok(failed.status > 0);
  assert.equal(read(stable), confirmed);
  assert.deepEqual(JSON.parse(read(pending)), { build: candidate });
  assert.equal(readlinkSync(current), release(candidate));
  assert.equal(lock(), 0);

  put(receipt, admitted);
  await cycle('external', bootstrap);
  put(intro, page);
  put(stable, '{');
  await cycle('manager', bootstrap);
  console.log('Device boot: independent first recovery, read-only ownership and failed admission passed');

  await exercisePreview({
    work, address, catalog, candidate, children, exe, reply, runOnce,
    start: inspect => launch('manager', release(candidate), address, inspect),
    startLive: (inspect, mode = 'manager') => launch(mode, release(candidate), address, inspect, mode === 'external'),
  });
}
