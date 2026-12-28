import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';
import test from 'node:test';
import { sourceGroups, workflowInputs } from '../deploy/inputs.mjs';

const workflow = '.github/workflows/carrot-web.yaml';

test('startup, PC replay and Carrot Vision dependencies are covered by the push filters', () => {
  const inputs = new Set(workflowInputs());
  for (const path of [
    'launch_chffrplus.sh', 'launch_env.sh', 'restart.sh', 'scripts/carrot_web_watchdog.sh', 'scripts/carrot_recovery.sh',
    'openpilot/selfdrive/carrot/carrot_server.py',
    'openpilot/__init__.py', 'openpilot/system/hardware/tici/agnos.py', 'openpilot/system/ui/updater.py',
    'openpilot/system/tests/test_launch_order.py', 'openpilot/system/tests/test_carrot_web_watchdog.py',
    'openpilot/system/camerad/cameras/nv12_info.h', 'third_party/linux/include/**',
    'openpilot/system/hardware/base.h', 'openpilot/system/hardware/hw.h', 'openpilot/system/hardware/pc/hardware.h',
    'openpilot/selfdrive/carrot/vision/**', 'openpilot/selfdrive/ui/onroad_native/Cargo.toml',
    ...['components', 'ingest', 'model', 'raster', 'recorder', 'scene', 'webgl']
      .map(name => 'openpilot/selfdrive/ui/onroad_native/crates/' + name + '/**'),
    'SConstruct', '**/SConscript', 'rednose_repo/site_scons/site_tools/rednose_filter.py',
  ]) assert.ok(inputs.has(path), 'missing workflow input: ' + path);
});

test('an external-only commit changes its manifest group, unrelated paths do not', t => {
  // Use only the groups under test. The candidate test checks every group in the real checkout.
  const repo = mkdtempSync(join(tmpdir(), 'carrot-inputs-'));
  t.after(() => rmSync(repo, { recursive: true, force: true }));
  const git = (...args) => execFileSync('git', args, { cwd: repo, encoding: 'utf8' });
  const put = (name, data) => {
    const path = join(repo, name);
    mkdirSync(dirname(path), { recursive: true });
    writeFileSync(path, data);
  };
  const commit = () => {
    git('add', '-f', '--all');
    git('-c', 'user.name=Fixture', '-c', 'user.email=test@example.invalid', '-c', 'commit.gpgSign=false', 'commit', '-qm', 'input');
    return sourceGroups(repo);
  };
  git('init', '-q');
  git('config', 'core.autocrlf', 'false');
  const selected = ['restart.sh', '**/SConscript', 'openpilot/selfdrive/carrot/webapp/**'];
  const patterns = workflowInputs().filter(pattern => selected.includes(pattern));
  assert.equal(patterns.length, selected.length);
  put(workflow, [
    'on:', '  push:', '    paths:',
    patterns.map(name => "      - '" + name + "'").join('\r\n\r\n'),
    '  workflow_dispatch:',
  ].join('\r\n'));
  put('restart.sh', 'initial');
  put('openpilot/selfdrive/modeld/SConscript', 'initial');
  put('openpilot/selfdrive/carrot/webapp/Cargo.toml', 'initial');
  const initial = commit();
  put('restart.sh', 'updated');
  const changed = commit();
  assert.deepEqual(Object.keys(initial).filter(key => initial[key] !== changed[key]), ['restart.sh']);
  put('openpilot/selfdrive/modeld/SConscript', 'updated');
  const native = commit();
  assert.deepEqual(Object.keys(changed).filter(key => changed[key] !== native[key]), ['**/SConscript']);
  put('unrelated.txt', 'not a build input');
  assert.deepEqual(commit(), native);
});
