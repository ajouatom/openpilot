// Runs under boot.sh, using the actual candidate.
import assert from 'node:assert/strict';
import { execFileSync, spawnSync } from 'node:child_process';
import {
  appendFileSync, chmodSync, lstatSync, mkdirSync, readFileSync, renameSync, writeFileSync,
} from 'node:fs';
import { join } from 'node:path';
import { digest } from '../deploy/inputs.mjs';
import {
  carrot, commitAll, createCheckout, deliverArchive, git, input, json, offlineHost, present,
} from './offline-host.mjs';

function deliver(work, bundle, catalog, repo) {
  const source = join(work, 'source');
  const origin = join(work, 'origin.git');
  const older = join(work, 'older');
  const clone = dest => git(work, 'clone', '-q', '--depth=1', 'file://' + origin, dest);
  createCheckout(work, source, catalog);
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
  deliverArchive(work, source, { archive, arch, commit });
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
  const { arch, build_id: build, files_sha256 } = json(join(bundle, 'manifest.json'));
  const { recover, root, repo, bootstrap, normal, next, stable, attempted, current, install, boot } =
    offlineHost(work, address, build);
  const older = deliver(work, bundle, catalog, repo);
  mkdirSync(root, { recursive: true });

  const head = git(repo, 'rev-parse', 'HEAD');
  const payload = carrot + '/web_prebuilt/' + arch;
  // The first start after a pull: nothing is installed yet, and the build runs.
  await recover(join(repo, payload, 'package'));
  const compressed = Object.keys(files_sha256).find(name => name.endsWith('.js.br'));
  assert.ok(compressed, 'expected a precompressed script in the candidate');
  for (const path of [payload + '/package/manifest.json', payload + '/package/static/intro.html', payload + '/package/' + compressed]) {
    appendFileSync(join(repo, path), ' '); // Still valid JSON, different bytes.
    commitAll(repo, 'alter ' + path); // A clean HEAD does not admit a package.
    install(false);
    git(repo, 'switch', '-q', '--detach', head);
  }
  // Only the package counts, not edited files and wrong modes elsewhere.
  appendFileSync(join(repo, input), 'dirty');
  chmodSync(join(repo, payload, 'package/static/intro.html'), 0o755);
  const temp = join(root, '.install-7000');
  mkdirSync(temp, { recursive: true });
  writeFileSync(join(temp, 'partial'), 'interrupted');
  install(true);
  git(repo, 'restore', '--', '.');
  assert.deepEqual(json(next), { build });
  assert.ok(!present(current) && !present(stable) && !present(temp));

  // Resume a direct pull at the boundary after durable bootstrap publication.
  const fresh = root + '.fresh';
  renameSync(repo, repo + '.fresh');
  renameSync(older, repo);
  renameSync(root, fresh);
  mkdirSync(root);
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

  // The checkout can advance between installation and the next launch.
  writeFileSync(join(repo, input), 'advanced before boot');
  commitAll(repo, 'advance checkout before boot');
  await boot(normal);
  git(repo, 'switch', '-q', '--detach', head);
  assert.deepEqual(json(attempted), { build });
  const confirmed = readFileSync(stable);
  install(true);
  assert.ok(!present(next));
  assert.deepEqual(readFileSync(stable), confirmed);

  // No published build, an incomplete delivery, and a complete but incompatible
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
  await rejectDelivery('incomplete package', /incomplete trial inventory/);

  // Give the next delivery a distinct identity. The server is deliberately
  // still the old binary so the final case fails the live health check.
  const replacement = head + '-' + arch + '-candidate';
  function replace(incompatible) {
    const manifest = join(repo, payload, 'package/manifest.json');
    const approval = join(repo, payload, 'release.json');
    const m = json(manifest);
    m.openpilot_commit = head;
    m.build_id = m.server_build_id = replacement;
    if (incompatible) m.protocol_version++;
    writeFileSync(manifest, JSON.stringify(m));
    writeFileSync(approval, JSON.stringify({ ...json(approval), source: head, manifest_sha256: digest(manifest) }));
  }
  replace(true);
  await rejectDelivery('unsupported protocol', /incompatible trial manifest/);
  replace(false);
  commitAll(repo, 'candidate with mismatched live identity');
  install(true);
  assert.deepEqual(json(next), { build: replacement });
  await boot(normal);
  assert.deepEqual(json(attempted), { build: replacement });
  assert.deepEqual(readFileSync(stable), confirmed);
  const failed = git(repo, 'rev-parse', 'HEAD');
  git(repo, 'switch', '-q', '--detach', head);
  install(true);
  assert.ok(!present(next), 'reinstalling the active build must not replace the failed attempt');
  git(repo, 'switch', '-q', '--detach', failed);
  install(true);
  assert.ok(!present(next), 'a failed launch must not be queued again');
  renameSync(repo, repo + '.offline');
  await boot(normal);
  writeFileSync(join(normal, 'static/intro.html'), 'damaged');
  await boot(bootstrap);
  // Without a usable checkout the kept copy shows the page.
  await recover(bootstrap);
  assert.deepEqual(stamps(), before);
  console.log('Offline: recovery page, shallow clone, direct pull, interrupted install, checkout drift, missing and incompatible releases, rollback passed');
}
