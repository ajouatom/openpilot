// Exercise the real installer and listener in boot.sh's disposable namespace.
import assert from 'node:assert/strict';
import { execFileSync, spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { copyFileSync, lstatSync, mkdirSync, readFileSync, readlinkSync, renameSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { digest } from '../deploy/inputs.mjs';
import { stageOffline, treeDigest } from '../deploy/offline.mjs';
import { checkAccess } from './boot-client.mjs';

export const carrot = 'openpilot/selfdrive/carrot';
export const input = carrot + '/webapp/source.txt';
export const json = path => JSON.parse(readFileSync(path, 'utf8'));
export const present = path => !!lstatSync(path, { throwIfNoEntry: false });
export const git = (cwd, ...args) => execFileSync('git', [
  '-c', 'user.name=Offline test', '-c', 'user.email=test@example.invalid', ...args,
], { cwd, encoding: 'utf8' }).trim();
export function commitAll(repo, message) {
  git(repo, 'add', '.');
  git(repo, 'commit', '-qm', message);
}

export function createCheckout(work, repo, catalog) {
  git(work, 'init', '-q', '-b', 'main', repo);
  mkdirSync(dirname(join(repo, input)), { recursive: true });
  copyFileSync(catalog, join(repo, 'openpilot/selfdrive/carrot_settings.json'));
}

// Bind the unmodified package to a synthetic source tree.
export function deliverArchive(work, repo, { archive, arch, commit }, format = 1) {
  const staged = join(work, 'delivery-' + commit);
  stageOffline(staged, archive, { format, arch, commit, tree: treeDigest(repo), sha256: digest(archive) });
  for (const folder of ['web', 'web_prebuilt']) {
    renameSync(join(staged, folder), join(repo, carrot, folder));
  }
  commitAll(repo, 'delivery ' + commit);
}

export function offlineHost(work, address, build, check = checkAccess) {
  assert.equal(work, process.env.CARROT_WEB_TRIAL);
  assert.match(work, /^\/tmp\/cw-test-[A-Za-z0-9]{8}$/);
  const root = join(work, 'data/carrot');
  const repo = join(work, 'data/openpilot');
  const bootstrap = join(root, 'bootstrap/7000');
  const release = id => join(root, 'releases/7000', id);
  const normal = release(build);
  const next = join(root, 'next-7000.json');
  const stable = join(root, 'stable-7000.json');
  const attempted = join(root, 'attempted-7000.json');
  const current = join(root, 'current-7000');
  const binary = join(work, 'bootstrap/carrot-web');
  const args = mode => ['device-trial', address, mode];

  const installed = () => [bootstrap, normal, next, stable, current, attempted].map(
    path => lstatSync(path, { bigint: true, throwIfNoEntry: false })?.ctimeNs,
  );
  function install(accepted, reason, source) {
    const previous = installed();
    const result = spawnSync(binary, ['device-trial', 'install', ...source ? [source] : []], { cwd: work, encoding: 'utf8', timeout: 45000 });
    assert.ifError(result.error);
    assert.equal(result.signal, null);
    assert.equal(result.status === 0, accepted, result.stderr);
    if (!accepted) assert.deepEqual(installed(), previous);
    if (reason) assert.match(result.stderr, reason);
  }

  async function boot(dir, expected = build, inspect) {
    const base = 'http://' + address + ':7000';
    const owner = spawn(binary, args('manager'), { cwd: work, stdio: 'inherit' });
    const exited = once(owner, 'exit');
    try {
      const deadline = performance.now() + 15000;
      for (;;) {
        assert.equal(owner.exitCode ?? owner.signalCode, null, 'manager exited during boot');
        assert.ok(performance.now() < deadline, 'failed to boot ' + dir);
        // During rollback the previous server can listen before it replaces
        // the old good record. Only finish once the same build is durable.
        const confirmed = dir === bootstrap
          ? !present(stable)
          : present(stable) && json(stable).good?.build === expected;
        if (confirmed && !present(next) && !present(join(root, 'trying-7000.json'))
            && present(current) && readlinkSync(current) === dir) {
          const health = await fetch(base + '/api/v1/health', { signal: AbortSignal.timeout(500) }).catch(() => null);
          if (health?.ok && (await health.json()).server_build_id === expected) break;
        }
        await delay(40);
      }
      assert.equal(readlinkSync('/proc/' + owner.pid + '/exe'), join(dir, 'carrot-web'));
      if (dir !== bootstrap) assert.deepEqual(json(stable).good, { build: expected });
      await check(base, expected, false);
      if (inspect) await inspect(base);
    } finally {
      owner.kill('SIGTERM');
      const timer = setTimeout(() => owner.kill('SIGKILL'), 6000);
      await exited.finally(() => clearTimeout(timer));
    }
    assert.equal(owner.exitCode, 0);
  }

  /** The page on 6999, straight from a folder as scripts/carrot_recovery.sh runs it, while a build holds the files. */
  async function recover(dir, expected = build) {
    const base = 'http://' + address + ':6999';
    mkdirSync(join(work, 'tmp'), { recursive: true });
    const builder = spawn('flock', ['-n', join(work, 'tmp/carrot_repo_update.lock'), 'sleep', '60'], { stdio: 'ignore' });
    const owner = spawn(join(dir, 'carrot-web'), ['recovery', address], { cwd: work, stdio: 'inherit' });
    const exited = once(owner, 'exit');
    const get = path => fetch(base + path, { signal: AbortSignal.timeout(1000) });
    try {
      const deadline = performance.now() + 15000;
      for (;;) {
        assert.equal(owner.exitCode ?? owner.signalCode, null, 'the recovery page ended');
        assert.ok(performance.now() < deadline, 'no recovery page from ' + dir);
        const health = await get('/api/v1/health').catch(() => null);
        if (health?.ok && (await health.json()).server_build_id === expected) break;
        await delay(40);
      }
      assert.match(await (await get('/')).text(), /Carrot Recovery/);
      assert.equal((await get('/settings')).status, 404);
      const { supported_features: features } = await (await get('/api/v1/capabilities')).json();
      for (const feature of ['preview_power', 'apply_power', 'recovery_push', 'capture_tmux', 'system_status']) {
        assert.ok(features.includes(feature), feature);
      }
      assert.ok(!features.includes('update_setting'));
    } finally {
      builder.kill('SIGTERM');
      owner.kill('SIGTERM');
      const timer = setTimeout(() => owner.kill('SIGKILL'), 6000);
      await exited.finally(() => clearTimeout(timer));
    }
    assert.equal(owner.exitCode, 0);
  }

  return { recover, root, repo, bootstrap, release, normal, next, stable, attempted, current, binary, install, boot };
}
