// The page on port 6999: everything it offers has to work while openpilot does not run.
import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, mkdirSync, readFileSync, renameSync, rmSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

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

    // Disconnect the remote after checking. Repair is strictly local.
    const repair = (key, options = {}) => api('system/update/apply', 'POST', {
      action: 'repair', head: before, target: before, branch: report.branch, keep: true, key, ...options,
    });
    const urlBefore = git(checkout, 'remote', 'get-url', 'origin');
    const saved = join(root, 'disconnected');
    renameSync(remote, saved);
    try {
      writeFileSync(join(checkout, 'version'), 'broken');
      writeFileSync(join(checkout, 'personal'), 'untouched');
      assert.equal((await repair('1123456789abcdef', { target: report.target })).outcome, 'conflict');
      assert.equal((await repair('2123456789abcdef', { keep: false })).outcome, 'dirty');
      assert.equal(readFileSync(join(checkout, 'version'), 'utf8'), 'broken');
      const result = await repair('3123456789abcdef');
      assert.equal(result.outcome, 'applied');
      assert.equal(git(checkout, 'show', result.kept + ':version'), 'broken');
      assert.equal(readFileSync(join(checkout, 'version'), 'utf8'), '1.0');
      assert.equal(readFileSync(join(checkout, 'personal'), 'utf8'), 'untouched');
      assert.equal(git(checkout, 'rev-parse', 'HEAD'), before);
      assert.equal(git(checkout, 'branch', '--show-current'), report.branch);
      assert.equal(git(checkout, 'remote', 'get-url', 'origin'), urlBefore);
      assert.equal((await repair('4123456789abcdef')).outcome, 'unchanged');
      rmSync(join(checkout, 'version'));
      await building(root, async () => {
        assert.equal((await repair('5123456789abcdef')).outcome, 'busy');
        assert.ok(!existsSync(join(checkout, 'version')));
      });
      assert.equal((await repair('6123456789abcdef')).outcome, 'applied');
      assert.equal(readFileSync(join(checkout, 'version'), 'utf8'), '1.0');
      rmSync(join(checkout, 'personal'));
    } finally {
      renameSync(saved, remote);
    }

    await browser(url);
    assert.equal(git(checkout, 'rev-parse', 'HEAD'), report.target);
    assert.ok(existsSync(restarted) && existsSync(rebuild), 'the page restarted the device and asked for a full build');
    rmSync(restarted);
    rmSync(rebuild);
  });
}
