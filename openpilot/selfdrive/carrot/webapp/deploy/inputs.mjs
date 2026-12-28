import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash, hash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { join, resolve } from 'node:path';

export const digest = path => hash('sha256', readFileSync(path));
const root = resolve(import.meta.dirname, '../../../../..');
const workflow = '.github/workflows/carrot-web.yaml';

// Match the workflow's positive path globs, including changes outside webapp.
export function workflowInputs(repo = root) {
  const yaml = readFileSync(join(repo, workflow), 'utf8').split(/\r?\n/)
    .filter(line => line.trim() && !line.trimStart().startsWith('#')).join('\n') + '\n';
  const push = yaml.match(/^  push:\n((?:    [^\n]*\n)+)/m)?.[1];
  const paths = push?.match(/^    paths:\n((?:      [^\n]*\n)+)/m)?.[1];
  assert.ok(paths, 'review the Carrot Web push paths');
  const filters = paths.trimEnd().split('\n').map(line => {
    const pattern = line.match(/^      - '([a-zA-Z0-9_./*+-]+)'$/)?.[1];
    assert.ok(pattern, 'review the workflow input filter: ' + line);
    return pattern;
  });
  assert.equal(new Set(filters).size, filters.length, 'duplicate workflow input');
  return filters;
}

// Include names and file boundaries so adding, removing or renaming an input changes its group.
export function sourceGroups(repo = root) {
  const filters = workflowInputs(repo);
  const groups = {};
  const git = (...args) => execFileSync('git', args, { cwd: repo, encoding: 'utf8' });
  const pathspecs = filters.map(pattern => ':(glob)' + pattern);
  if (process.env.GITHUB_ACTIONS) git('diff', '--exit-code', '--quiet', 'HEAD', '--', ...pathspecs);
  for (const [i, pattern] of filters.entries()) {
    const names = git('ls-files', '-z', '--', pathspecs[i]).split('\0').filter(Boolean);
    assert.ok(names.length, 'unmatched build filter: ' + pattern);
    const group = createHash('sha256');
    for (const name of names) group.update(name + '\0' + digest(join(repo, name)) + '\0');
    groups[pattern] = group.digest('hex');
  }
  return groups;
}

export function nativeInputs() {
  const dir = process.env.CARROT_WEB_NATIVE_DIR;
  assert.ok(dir, 'missing candidate build directory');
  const capnp = execFileSync('python3', ['-c', 'import capnproto; print(capnproto.LIB_DIR)'], { encoding: 'utf8' }).trim();
  const cxx = process.env.CXX || 'c++';
  const run = (command, ...args) => execFileSync(command, args, { encoding: 'utf8' }).trim();
  return {
    toolchain: {
      rustc: run('rustc', '-Vv'), capnp: run('capnp', '--version'), cxx: run(cxx, '--version').split('\n')[0],
      libc: run('getconf', 'GNU_LIBC_VERSION'), node: process.version,
    },
    native_sha256: {
      'services.h': digest(join(dir, 'cereal/services.h')),
      'libmsgq.a': digest(join(dir, 'libmsgq.a')),
      'libcereal.a': digest(join(dir, 'libcereal.a')),
      'libcapnp.a': digest(join(capnp, 'libcapnp.a')),
      'libkj.a': digest(join(capnp, 'libkj.a')),
      'libstdc++.a': digest(run(cxx, '-print-file-name=libstdc++.a')),
    },
  };
}
