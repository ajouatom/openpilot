// The page on port 6999: everything it offers has to work while openpilot does not run.
import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, mkdirSync, rmSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { prepareModels, readRecoveryFiles } from './models.mjs';

function git(cwd, ...args) {
  return execFileSync('git', ['-c', 'user.name=Test', '-c', 'user.email=test@example.invalid', ...args], {
    cwd, encoding: 'utf8',
    env: { PATH: process.env.PATH, GIT_ALLOW_PROTOCOL: 'file', GIT_CONFIG_NOSYSTEM: '1', GIT_CONFIG_GLOBAL: '/dev/null' },
  }).trim();
}

/** Holds the lock that launch_chffrplus.sh keeps for the whole build. */
async function building(root, run) {
  const child = spawn('flock', ['-n', join(root, 'git.lock'), 'sh', '-c', 'echo held; read _'], { stdio: ['pipe', 'pipe', 'inherit'] });
  const closed = once(child, 'close');
  await once(child.stdout, 'data', { signal: AbortSignal.timeout(5000) });
  try { return await run(); } finally {
    child.stdin.end('\n');
    await closed;
  }
}

export async function verifyRecovery(root, withHost, browser) {
  prepareModels(root);
  const external = ['selection.json', 'boot-selection.json', 'state.json', 'jetson-library.json'];
  const models = join(root, 'models');
  writeFileSync(join(models, 'jetson-library.json'), '{');
  const capture = () => readRecoveryFiles(models, external);
  const preserved = capture();
  // Neither an incomplete deployment nor a bad inventory may block internal repair.
  writeFileSync(join(root, 'catalog/catalog.json'), '{');
  for (const path of ['recovery', 'terminal/login', 'diagnostics', 'remote', 'data/state']) mkdirSync(join(root, path), { recursive: true });
  writeFileSync(join(root, 'diagnostics/tmux.txt'), 'build output\n');
  const remote = join(root, 'remote');
  const checkout = join(root, 'checkout');
  git(remote, 'init', '-q', '-b', 'release');
  for (const version of ['1.0', '1.1']) {
    writeFileSync(join(remote, 'version'), version);
    git(remote, 'add', 'version');
    git(remote, 'commit', '-qm', version);
    if (version === '1.0') git(remote, 'clone', '-q', '--no-local', '.', checkout);
  }
  const before = git(checkout, 'rev-parse', 'HEAD');
  // The version that ran last, as the manager wrote it down.
  for (const [name, value] of Object.entries({ GitCommit: before, GitBranch: 'release' })) writeFileSync(join(root, 'params/d', name), value);
  const restarted = join(root, 'recovery/restarted');
  const rebuild = join(root, 'data/rebuild_all.request');

  await withHost('full', async (api, url) => {
    const page = path => fetch(url + path, { redirect: 'manual', signal: AbortSignal.timeout(5000) });
    assert.match(await (await page('/')).text(), /<title>Carrot Recovery · 6999<\/title>/);
    for (const path of ['/settings', '/intro', '/recovery.html']) assert.equal((await page(path)).status, 404, path);

    // The recovery host only changes the next internal choice, under the same
    // stale-selection check as the main web. Never change the current boot.
    const path = 'system/models';
    const initial = await api(path);
    assert.equal(initial.internal.pending, 'cd210');
    assert.equal(initial.gpu, null);
    const pin = { kind: 'internal', expected: initial.internal.pending, id: 'k-model' };
    const pinned = await api(path, 'PATCH', pin);
    assert.equal(pinned.internal.pending, pin.id);
    assert.equal(pinned.internal.current, initial.internal.current);
    await api(path, 'PATCH', pin, 409);
    await api(path, 'PATCH', { kind: 'external', expected: 'n16', id: 'springbock' }, 503);
    await api(path + '/retry', 'POST', { key: '0'.repeat(64) }, 503);
    const reset = await api(path, 'PATCH', { kind: 'internal', expected: pin.id, id: initial.internal.pending });
    assert.equal(reset.internal.pending, initial.internal.pending);

    assert.deepEqual(initial.external.options, []);
    assert.equal(initial.internal.current, 'cd210');
    await api(path, 'PATCH', { ...pin, id: 'springbock-noo-v8' }, 400);
    for (const id of ['n16', 'md-v3', 'flip-flop', 'light-speed', 'light-speed-2', 'springbock', 'springbock-noo-v8']) {
      writeFileSync(join(models, 'selection.json'), JSON.stringify({ selected: id }));
      const keep = capture();
      const next = await api(path, 'PATCH', pin);
      assert.equal(next.internal.pending, pin.id);
      await api(path, 'PATCH', { ...pin, expected: pin.id, id: initial.internal.pending });
      assert.deepEqual(capture(), keep);
    }
    writeFileSync(join(models, 'selection.json'), preserved[0]);
    assert.equal(initial.jetlink, null);
    assert.deepEqual(capture(), preserved);

    // A build holds the files. Reading stays possible, and nothing is changed underneath it.
    const report = await api('system/update/check', 'POST');
    assert.equal(report.state, 'available');
    const install = {
      action: 'install', head: report.head, branch: report.branch, name: report.upstream,
      target: report.target, key: '0123456789abcdef',
    };
    await building(root, async () => {
      assert.equal((await api('system/update')).head, before);
      assert.equal((await api('system/update/apply', 'POST', install)).outcome, 'busy');
    });
    assert.equal(git(checkout, 'rev-parse', 'HEAD'), before);

    await browser(url);
    assert.deepEqual(capture(), preserved);
    assert.equal(git(checkout, 'rev-parse', 'HEAD'), report.target);
    assert.ok(existsSync(restarted) && existsSync(rebuild), 'the page restarted the device and asked for a full build');
    rmSync(restarted);
    rmSync(rebuild);
  });
}
