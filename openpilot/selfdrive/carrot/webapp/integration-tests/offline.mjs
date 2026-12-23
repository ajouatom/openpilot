// Runs under boot.sh, using the actual candidate and an ephemeral approval key.
import assert from 'node:assert/strict';
import { execFileSync, spawn, spawnSync } from 'node:child_process';
import { generateKeyPairSync, sign } from 'node:crypto';
import { once } from 'node:events';
import {
  appendFileSync, copyFileSync, lstatSync, mkdirSync, readFileSync, readlinkSync, renameSync, writeFileSync,
} from 'node:fs';
import { dirname, join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { digest } from '../deploy/inputs.mjs';
import { stageOffline, treeDigest } from '../deploy/offline.mjs';
import { checkAccess } from './boot-client.mjs';

const carrot = 'openpilot/selfdrive/carrot';
const input = carrot + '/webapp/source.txt';
const json = path => JSON.parse(readFileSync(path, 'utf8'));
const present = path => !!lstatSync(path, { throwIfNoEntry: false });
const raw = key => Buffer.from(key.export({ format: 'jwk' }).x, 'base64url');
const git = (cwd, ...args) => execFileSync('git', [
  '-c', 'user.name=Offline test', '-c', 'user.email=test@example.invalid', ...args,
], { cwd, encoding: 'utf8' }).trim();
function commitAll(repo, message) {
  git(repo, 'add', '.');
  git(repo, 'commit', '-qm', message);
}

function deliver(work, bundle, catalog, repo, privateKey) {
  const source = join(work, 'source');
  const origin = join(work, 'origin.git');
  const older = join(work, 'older');
  const clone = dest => git(work, 'clone', '-q', '--depth=1', 'file://' + origin, dest);
  git(work, 'init', '-q', '-b', 'main', source);
  mkdirSync(dirname(join(source, input)), { recursive: true });
  copyFileSync(catalog, join(source, 'openpilot/selfdrive/carrot_settings.json'));
  writeFileSync(join(source, input), 'old');
  commitAll(source, 'original checkout');
  git(work, 'clone', '-q', '--bare', source, origin);
  clone(older);
  writeFileSync(join(source, input), 'updated');
  commitAll(source, 'skipped source revision');
  const skipped = git(source, 'rev-parse', 'HEAD');

  // The small Git fixture supplies the tree binding. Keep the real binary's
  // compiled source ID and manifest intact, even when that object is absent.
  const { arch, openpilot_commit: commit } = json(join(bundle, 'manifest.json'));
  const archive = join(work, 'candidate.tar.gz');
  execFileSync('tar', ['-C', bundle, '-czf', archive, '.']);
  const staged = join(work, 'delivery');
  const release = stageOffline(staged, archive, { arch, commit, tree: treeDigest(source), sha256: digest(archive) });
  writeFileSync(join(dirname(release), 'release.sig'), sign(null, readFileSync(release), privateKey));
  for (const folder of ['web', 'web_prebuilt']) {
    renameSync(join(staged, folder), join(source, carrot, folder));
  }
  commitAll(source, 'signed delivery');
  git(source, 'push', '-q', origin, 'main');
  git(older, 'pull', '-q', '--ff-only');
  assert.equal(git(older, 'rev-list', '--count', 'HEAD'), '3');
  clone(repo);
  renameSync(origin, origin + '.offline');
  assert.equal(git(repo, 'rev-parse', 'HEAD'), git(older, 'rev-parse', 'HEAD'));
  assert.equal(git(repo, 'rev-list', '--count', 'HEAD'), '1');
  for (const id of [skipped, commit]) {
    assert.ok(spawnSync('git', ['cat-file', '-e', id], { cwd: repo }).status > 0);
  }
  return older;
}

export async function exerciseOffline({ work, bundle, address, catalog }) {
  assert.equal(work, process.env.CARROT_WEB_TRIAL);
  assert.match(work, /^\/tmp\/cw-test-[A-Za-z0-9]{8}$/);
  const root = join(work, 'data/carrot');
  const repo = join(work, 'data/openpilot');
  const trust = join(root, 'trust/7000');
  const bootstrap = join(root, 'bootstrap/7000');
  const { arch, build_id: build, files_sha256 } = json(join(bundle, 'manifest.json'));
  const normal = join(root, 'releases/7000', build);
  const next = join(root, 'next-7000.json');
  const stable = join(root, 'stable-7000.json');
  const attempted = join(root, 'attempted-7000.json');
  const current = join(root, 'current-7000');
  const binary = join(work, 'bootstrap/carrot-web');
  const args = mode => ['device-trial', address, mode];
  const { publicKey, privateKey } = generateKeyPairSync('ed25519');
  const older = deliver(work, bundle, catalog, repo, privateKey);

  const installed = () => [bootstrap, normal, next, stable, current, attempted].map(
    path => lstatSync(path, { bigint: true, throwIfNoEntry: false })?.ctimeNs,
  );
  function install(accepted, reason) {
    const previous = installed();
    const result = spawnSync(binary, ['device-trial', 'install'], { cwd: work, encoding: 'utf8', timeout: 45000 });
    assert.ifError(result.error);
    assert.equal(result.signal, null);
    assert.equal(result.status === 0, accepted, result.stderr);
    if (!accepted) assert.deepEqual(installed(), previous);
    if (reason) assert.match(result.stderr, reason);
  }

  mkdirSync(trust, { recursive: true });
  writeFileSync(join(trust, 'current.pub'), raw(generateKeyPairSync('ed25519').publicKey));
  install(false);
  writeFileSync(join(trust, 'next.pub'), raw(publicKey));
  const head = git(repo, 'rev-parse', 'HEAD');
  const payload = carrot + '/web_prebuilt/' + arch;
  const compressed = Object.keys(files_sha256).find(name => name.endsWith('.js.br'));
  assert.ok(compressed, 'expected a precompressed script in the candidate');
  for (const path of [payload + '/release.json', payload + '/package/static/intro.html', payload + '/package/' + compressed, input]) {
    appendFileSync(join(repo, path), ' '); // Still valid JSON, different signed bytes.
    commitAll(repo, 'alter ' + path); // A clean HEAD alone is insufficient.
    install(false);
    git(repo, 'switch', '-q', '--detach', head);
  }
  // The tracked files in the worktree must agree with the signed commit too.
  appendFileSync(join(repo, input), 'dirty');
  install(false);
  git(repo, 'restore', '--', input);
  const temp = join(root, '.install-7000');
  mkdirSync(temp, { recursive: true });
  writeFileSync(join(temp, 'partial'), 'interrupted');
  install(true);
  assert.deepEqual(json(next), { build });
  assert.ok(!present(current) && !present(stable) && !present(temp));

  // Resume a direct pull at the boundary after durable bootstrap publication.
  const fresh = root + '.fresh';
  renameSync(repo, repo + '.fresh');
  renameSync(older, repo);
  renameSync(root, fresh);
  mkdirSync(trust, { recursive: true });
  writeFileSync(join(trust, 'current.pub'), raw(publicKey));
  renameSync(join(fresh, 'bootstrap'), join(root, 'bootstrap'));
  const protectedPaths = [join(bootstrap, 'carrot-web')];
  for (const dir of [join(root, 'state'), join(root, 'releases/6999')]) {
    mkdirSync(dir, { recursive: true });
    const file = join(dir, 'untouched');
    writeFileSync(file, 'preserve');
    protectedPaths.push(dir, file);
  }
  const stamps = () => protectedPaths.map(path => lstatSync(path, { bigint: true }).ctimeNs);
  const before = stamps();
  install(true);
  assert.deepEqual(json(next), { build });
  assert.ok(!present(current) && !present(stable));
  assert.notEqual(lstatSync(join(normal, 'carrot-web')).ino, lstatSync(join(bootstrap, 'carrot-web')).ino);

  async function boot(dir) {
    const base = 'http://' + address + ':7000';
    const owner = spawn(binary, args('manager'), { cwd: work, stdio: 'inherit' });
    const exited = once(owner, 'exit');
    try {
      const deadline = performance.now() + 15000;
      for (;;) {
        assert.equal(owner.exitCode ?? owner.signalCode, null, 'manager exited during boot');
        assert.ok(performance.now() < deadline, 'failed to boot ' + dir);
        if (!present(next) && !present(join(root, 'trying-7000.json')) && present(stable) === (dir === normal)
            && present(current) && readlinkSync(current) === dir) {
          const health = await fetch(base + '/api/v1/health', { signal: AbortSignal.timeout(500) }).catch(() => null);
          if (health?.ok && (await health.json()).server_build_id === build) break;
        }
        await delay(40);
      }
      assert.equal(readlinkSync('/proc/' + owner.pid + '/exe'), join(dir, 'carrot-web'));
      if (dir === normal) assert.deepEqual(json(stable).good, { build });
      await checkAccess(base, build, false);
    } finally {
      owner.kill('SIGTERM');
      const timer = setTimeout(() => owner.kill('SIGKILL'), 6000);
      await exited.finally(() => clearTimeout(timer));
    }
    assert.equal(owner.exitCode, 0);
  }

  // The checkout can advance between installation and the next launch.
  // A rejected proposal must not replay on reboot or block a fresh install.
  writeFileSync(join(repo, input), 'advanced before boot');
  commitAll(repo, 'advance checkout before boot');
  await boot(bootstrap);
  git(repo, 'switch', '-q', '--detach', head);
  await boot(bootstrap);
  install(true);
  assert.deepEqual(json(next), { build });
  await boot(normal);
  assert.deepEqual(json(attempted), { build });
  const confirmed = readFileSync(stable);
  install(true);
  assert.ok(!present(next));
  assert.deepEqual(readFileSync(stable), confirmed);

  // No published build, an incomplete delivery, and a signed but incompatible
  // manifest must each leave the confirmed installation bootable.
  async function rejectDelivery(message, reason) {
    commitAll(repo, message);
    install(false, reason);
    await boot(normal);
    assert.deepEqual(readFileSync(stable), confirmed);
    git(repo, 'switch', '-q', '--detach', head);
  }
  git(repo, 'rm', '-qr', '--', payload);
  await rejectDelivery('no published build');
  git(repo, 'rm', '-q', '--', payload + '/package/' + compressed);
  await rejectDelivery('incomplete package', /inconsistent delivery files/);

  // Give the next delivery a distinct identity. The server is deliberately
  // still the old binary so the final case fails the live health check.
  const replacement = head + '-' + arch + '-candidate';
  function signReplacement(incompatible) {
    const manifest = join(repo, payload, 'package/manifest.json');
    const approval = join(repo, payload, 'release.json');
    const m = json(manifest);
    m.openpilot_commit = head;
    m.build_id = m.server_build_id = replacement;
    if (incompatible) m.protocol_version++;
    writeFileSync(manifest, JSON.stringify(m));
    writeFileSync(approval, JSON.stringify({ ...json(approval), source: head, manifest_sha256: digest(manifest) }));
    writeFileSync(join(repo, payload, 'release.sig'), sign(null, readFileSync(approval), privateKey));
  }
  signReplacement(true);
  await rejectDelivery('unsupported protocol', /incompatible trial manifest/);
  signReplacement(false);
  commitAll(repo, 'candidate with mismatched live identity');
  install(true);
  assert.deepEqual(json(next), { build: replacement });
  await boot(normal);
  assert.deepEqual(json(attempted), { build: replacement });
  assert.deepEqual(readFileSync(stable), confirmed);
  install(true);
  assert.ok(!present(next), 'a failed launch must not be queued again');
  renameSync(repo, repo + '.offline');
  await boot(normal);
  writeFileSync(join(normal, 'static/intro.html'), 'damaged');
  await boot(bootstrap);
  assert.deepEqual(stamps(), before);
  console.log('Offline: signed shallow clone, direct pull, interrupted install, checkout drift, missing and incompatible releases, rollback passed');
}
