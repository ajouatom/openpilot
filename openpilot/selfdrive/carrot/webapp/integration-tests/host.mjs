// Run the real HTTP router, built assets and Git file transport in one disposable tree.
import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { copyFileSync, mkdirSync, mkdtempSync, readdirSync, readFileSync, rmSync, statSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { createInterface } from 'node:readline';
import { stageStatic } from '../deploy/static.mjs';
import { startVision } from './vision.mjs';
import { prepareModels, verifyModels } from './models.mjs';
import { verifyBackup } from './backup.mjs';
import { verifyRestore } from './restore.mjs';
import { prepareSettings, verifySettings } from './settings.mjs';
import { verifyIntro } from './intro.mjs';
import { verifyDashcam } from './dashcam.mjs';
import { verifyLifecycle } from './lifecycle.mjs';
import { verifyCommands } from './commands.mjs';
import { verifyTerminal } from './terminal.mjs';
import { verifySupport } from './support.mjs';
import { verifyRecovery } from './recovery.mjs';
import { verifyPower } from './power.mjs';
import { checkAssistantHost } from './assistant.mjs';
import { compileAndroid, discover, restoreAndroid } from './android.mjs';
import { verifyDiagnostics } from './diagnostics.mjs';
import { verifySshKeys } from './ssh-keys.mjs';
import { verifyObd } from './obd.mjs';
import { verifyRecordings } from './recordings.mjs';
import { verifyUpload } from './upload.mjs';
import { verifyDriveTools } from './drive-tools.mjs';
import { verifyDestination } from './destination.mjs';
import { verifyMapbox } from './mapbox.mjs';

const dir = mkdtempSync(join(tmpdir(), 'carrot-host-'));
const binary = join(dir, 'trial_host');
const root = join(dir, 'fixture');
const brightness = 'ShowCustomBrightness';
const ev6 = 'Kia EV6 (with HDA II) 2022-24';
const settings = join(root, 'data/state/web_settings.json');
const policy = { auto_update_git_pull: false, auto_update_reboot: 'park' };

function git(...args) {
  return execFileSync('git', ['-c', 'user.name=Test', '-c', 'user.email=test@example.invalid', ...args], {
    cwd: join(root, 'remote'), encoding: 'utf8',
    env: { PATH: process.env.PATH, GIT_ALLOW_PROTOCOL: 'file', GIT_CONFIG_NOSYSTEM: '1', GIT_CONFIG_GLOBAL: '/dev/null' },
  }).trim();
}

// The trial host does not run manager. Publish its startup Params only at boot.
function boot() {
  const GitCommit = git('-C', '../checkout', 'rev-parse', 'HEAD');
  const GitBranch = git('-C', '../checkout', 'branch', '--show-current');
  const [, Version] = readFileSync(join(root, 'checkout/openpilot/common/version.h'), 'utf8').match(/COMMA_VERSION "(.+)"/);
  for (const [name, value] of Object.entries({ GitCommit, GitBranch, Version })) {
    writeFileSync(join(root, 'params/d', name), value);
  }
}

function prepareHost(directory) {
  const fixture = join(directory, 'fixture');
  copyFileSync(process.argv[2], join(directory, 'trial_host'));
  for (const path of ['jobs', 'params/d', 'shm/params/d', 'data/state', 'training']) {
    mkdirSync(join(fixture, path), { recursive: true });
  }
  copyFileSync(new URL('../../../assets/training/step0.png', import.meta.url), join(fixture, 'training/step0.png'));
  writeFileSync(join(fixture, 'params/.lock'), '');
  return fixture;
}

function prepare() {
  prepareHost(dir);
  stageStatic(dir);
  mkdirSync(join(root, 'remote/openpilot/common'), { recursive: true });
  prepareModels(root);
  for (const [name, value] of Object.entries({
    [brightness]: '37', IsMetric: '1', CarName: 'HYUNDAI_SONATA', CarSelected3: 'MOCK', SupportedCars: ev6 + '\n',
  })) writeFileSync(join(root, 'params/d', name), value);
  writeFileSync(settings, JSON.stringify({ web_language: '', keep: 'preserved', web_upload_url: 'https://current.invalid', toss_upload_url: 'https://old.invalid' }));
  git('init', '-q', '-b', 'release');
  for (const version of ['1.0', '1.1', '2.0']) {
    if (version === '2.0') git('switch', '-q', '-c', 'preview');
    writeFileSync(join(root, 'remote/openpilot/common/version.h'), '#define COMMA_VERSION "' + version + '"\n');
    git('add', 'openpilot/common/version.h');
    git('commit', '-qm', version);
    if (version === '1.0') git('clone', '-q', '--no-local', '.', '../checkout');
  }
  boot();
  execFileSync(binary, ['seed']);
}

// Include file identity and timestamps to catch a rewrite of identical bytes.
function snapshot(directory = root) {
  const entries = {};
  for (const path of readdirSync(directory, { recursive: true }).sort()) {
    const file = join(directory, path);
    const meta = statSync(file, { bigint: true });
    if (meta.isFile()) entries[path] = [meta.ino, meta.mtimeNs, readFileSync(file)];
  }
  return entries;
}

async function browser(url, phase) {
  // Keep the loopback diagnostic service responsive while Chrome exercises the relay.
  const args = ['support', 'recovery'].includes(phase) ? [`web/scripts/${phase}-browser.mjs`, url] : ['web/scripts/host-browser.mjs', url, phase];
  const child = spawn(process.execPath, args, { stdio: 'inherit', timeout: 90000 });
  const [code, signal] = await once(child, 'close');
  assert.equal(code, 0, 'host browser ' + phase + ' stopped with ' + (signal ?? code));
}

async function withHost(mode, run, { directory = dir, relay = false, graceful = false } = {}) {
  const vision = relay ? await startVision() : undefined;
  const host = spawn(join(directory, 'trial_host'), vision ? [mode, String(vision.port)] : [mode], { stdio: ['ignore', 'pipe', 'inherit'] });
  const closed = once(host, 'close');
  const output = createInterface({ input: host.stdout });
  try {
    const [url] = await once(output, 'line', { signal: AbortSignal.timeout(10000) });
    assert.match(url, /^http:\/\/127\.0\.0\.1:\d+$/);
    async function api(path, method = 'GET', payload, expected = 200) {
      const response = await fetch(url + '/api/v1/' + path, {
        method, headers: { Origin: url, 'Content-Type': 'application/json' },
        body: JSON.stringify(payload), signal: AbortSignal.timeout(15000),
      });
      assert.equal(response.status, expected, mode + ' ' + method + ' ' + path + ' returned ' + response.status);
      if (expected === 204) return;
      const result = await response.json();
      if (expected === 503) assert.equal(result.code, 'UNAVAILABLE');
      return result;
    }
    await run(api, url);
    vision?.verify();
  } finally {
    vision?.close();
    output.close();
    host.kill();
    const [code] = await closed;
    if (mode === 'full' && graceful) assert.equal(code, 0);
  }
}

function install(report) {
  return { action: 'install', head: report.head, branch: report.branch, name: report.upstream,
    target: report.target, key: '0123456789abcdef' };
}

async function limited(mode) {
  const before = snapshot();
  await withHost(mode, async (api, url) => {
    const unavailable = await fetch(url + '/xiaoge/api/status', { signal: AbortSignal.timeout(5000) });
    assert.equal(unavailable.status, 503);
    assert.equal((await unavailable.json()).code, 'vision_unavailable');
    const features = new Set((await api('capabilities')).supported_features);
    if (mode === 'read') await verifyBackup(api, url);
    assert.ok(features.has('intro_state'));
    const intro = await api('intro/state');
    assert.equal(intro.should_show, false);
    assert.ok(features.has('get_models'));
    const models = await api('system/models');
    assert.equal(models.gpu.retry_key, null);
    assert.equal(models.gpu.active, false);
    assert.equal(models.gpu.loading, true);
    const initial = await api('settings/snapshot');
    const profiles = await api('settings/profiles');
    const audit = await api('settings/audit');
    const changes = await api('settings/history');
    const jobs = await api('jobs');
    const update = await api('system/update');
    const active = jobs.jobs.find(job => job.cancelable);
    assert.equal(jobs.jobs.length, 2);
    assert.ok(active);
    assert.equal((await api('jobs/' + active.job_id)).status, active.status);
    assert.equal((await api('system/update/history', 'POST', {
      head: update.head, offset: 0, date: '', query: '',
    })).commits.length, 1);
    for (const path of ['device/settings', 'device/vehicle', 'system/status', 'web-settings', 'web-settings/upload', 'system/update/policy', 'system/update/worktree']) {
      await api(path);
    }
    for (const name of ['settings_snapshot', 'setting_profiles', 'settings_audit', 'settings_history', 'read_preferences',
      'get_stock_settings', 'vehicle_selection', 'list_jobs', 'read_upload_preference', 'update_status', 'commit_history', 'update_policy', 'update_worktree']) {
      assert.ok(features.has(name), name);
    }
    assert.equal(initial.can_customize, undefined);
    assert.equal(profiles.can_manage, false);
    const pending = install(update);
    for (const [name, method, path, body] of [
      ['complete_intro', 'POST', 'intro/complete', { expected_revision: intro.revision, setup: { kind: 'skip' } }],
      ['reset_upload_preference', 'DELETE', 'web-settings/upload'],
      ['update_preferences', 'PATCH', 'web-settings', { web_language: 'en' }],
      ['save_settings_baseline', 'POST', 'settings/baseline', { expected_revision: audit.revision }],
      ['set_setting_favorite', 'PATCH', 'settings/favorites', { name: brightness, favorite: true }],
      ['import_setting_units', 'POST', 'settings/unit/import', { units: { PathOffset: 1 } }],
      ['update_setting_unit', 'PATCH', 'settings/unit', { name: 'PathOffset', index: 1, expected_index: 0 }],
      ['manage_setting_profile', 'POST', 'settings/profiles', { expected_revision: profiles.revision, action: 'create', name: 'Test' }],
      ['apply_setting_profile', 'POST', 'settings/profiles/apply', { expected_revision: profiles.revision, id: '__default', keys: [brightness] }],
      ['previous_backup', 'GET', 'system/backup/previous'],
      ['restore_backup', 'POST', 'system/backup/restore', {
        payload: JSON.stringify({ [brightness]: '42' }), keys: [brightness], expected_revision: 'old',
      }],
      ['update_stock_setting', 'PATCH', 'device/settings', { key: 'IsMetric', version: 'old', value: '0', confirmed: false }],
      ['select_vehicle', 'PATCH', 'device/vehicle', { name: ev6, version: 'old' }],
      ['select_model', 'PATCH', 'system/models', { kind: 'internal', expected: 'old', id: 'new' }],
      ['retry_model', 'POST', 'system/models/retry', { key: 'old' }],
      ['save_update_policy', 'PATCH', 'system/update/policy', { auto_update_reboot: { expected: 'off', value: 'park' } }],
      ['check_update', 'POST', 'system/update/check'],
      ['apply_update', 'POST', 'system/update/apply', pending],
      ['submit_update', 'POST', 'system/update/jobs', pending],
      ['cancel_job', 'POST', 'jobs/' + active.job_id + '/cancel'],
      ['record_job_notice', 'POST', 'jobs/notice', { action: 'settings_copied', count: 1 }],
      ['clear_finished_jobs', 'DELETE', 'jobs/finished'],
      ['setting_popular_values', 'GET', 'settings/popular'],
      ['refresh_setting_popular_values', 'POST', 'settings/popular/refresh'],
    ]) {
      assert.equal(features.has(name), false, name);
      await api(path, method, body, 503);
    }
    const writable = mode === 'brightness';
    assert.equal(features.has('update_setting'), writable);
    assert.deepEqual(Object.keys(initial.versions ?? {}), writable ? [brightness] : []);
    await api('settings/value', 'PATCH', {
      name: 'ShowModelView', value: 1, expected_version: initial.versions?.[brightness] ?? 'old',
    }, writable ? 400 : 503);
    assert.equal(initial.values[brightness], 37);
    for (const value of writable ? [42, 37] : [42]) {
      const current = await api('settings/snapshot');
      await api('settings/value', 'PATCH', {
        name: brightness, value, expected_version: current.versions?.[brightness] ?? 'old',
      }, writable ? 200 : 503);
      assert.equal((await api('settings/snapshot')).values[brightness], writable ? value : 37);
    }
    assert.deepEqual(await api('jobs'), jobs);
    assert.deepEqual(await api('settings/audit'), audit);
    assert.deepEqual(await api('settings/history'), changes);
    assert.deepEqual(await api('settings/profiles'), profiles);
  });
  const after = snapshot();
  if (mode === 'brightness') {
    const key = 'params/d/' + brightness;
    assert.equal(after[key][2].toString(), '37');
    delete before[key];
    delete after[key];
  }
  assert.deepEqual(after, before);
  console.log(mode + ' host passed, file and job changes confined to the enabled stores');
}

try {
  prepare();
  const androidDir = mkdtempSync(join(dir, 'android-'));
  const android = await compileAndroid(androidDir);
  const androidRoot = prepareHost(androidDir);
  await withHost('read', async (_, url) => {
    const name = await fetch(url + '/api/params_bulk?names=CarName', { redirect: 'error' });
    assert.deepEqual(await name.json(), { ok: true, values: { CarName: 0 } });
    const path = url + '/api/params_bulk?names=ClusterHud,ClusterHudConnected,ClusterHudDebug,IsOnroad';
    async function demand(values) {
      const res = await fetch(path, { redirect: 'error', headers: { 'Accept-Encoding': 'identity' } });
      assert.equal(res.status, 200);
      assert.equal(res.headers.get('cache-control'), 'no-store');
      assert.equal(res.headers.get('content-encoding'), null);
      const body = await res.text();
      assert.equal(Number(res.headers.get('content-length')), Buffer.byteLength(body));
      assert.deepEqual(JSON.parse(body), { ok: true, values });
    }
    await demand({ ClusterHud: 0, ClusterHudConnected: false, ClusterHudDebug: 0, IsOnroad: false });
    const fields = { ClusterHud: '1', ClusterHudConnected: '1', ClusterHudDebug: '0', IsOnroad: '1' };
    for (const [key, value] of Object.entries(fields)) writeFileSync(join(androidRoot, 'params/d', key), value);
    await demand({ ClusterHud: 1, ClusterHudConnected: true, ClusterHudDebug: 0, IsOnroad: true });
    writeFileSync(join(androidRoot, 'params/d/ClusterHudConnected'), '2');
    await demand({ ClusterHud: 1, ClusterHudConnected: false, ClusterHudDebug: 0, IsOnroad: true });
    for (const suffix of [',private', '&names=CarName', ',CarName']) {
      assert.equal((await fetch(path + suffix)).status, 404);
    }
  }, { directory: androidDir });
  await restoreAndroid(androidRoot, run => withHost('full', run, { directory: androidDir }), android);
  await limited('read');
  await limited('brightness');
  const restoreDir = mkdtempSync(join(dir, 'restore-'));
  await verifyRestore(prepareHost(restoreDir), run => withHost('full', run, { directory: restoreDir }));
  const directory = mkdtempSync(join(dir, 'settings-'));
  const fixture = prepareHost(directory);
  prepareSettings(fixture);
  await withHost('full', api => verifySettings(fixture, api), { directory });
  const introDir = mkdtempSync(join(dir, 'intro-'));
  await verifyIntro(prepareHost(introDir), run => withHost('full', run, { directory: introDir }), snapshot);
  const dashcamDir = mkdtempSync(join(dir, 'dashcam-'));
  await verifyDashcam(prepareHost(dashcamDir), (mode, run) => withHost(mode, run, { directory: dashcamDir }));
  const lifecycleDir = mkdtempSync(join(dir, 'lifecycle-'));
  await verifyLifecycle(prepareHost(lifecycleDir), (mode, run) => withHost(mode, run, { directory: lifecycleDir, graceful: true }));
  if (process.platform === 'linux') {
    const terminalDir = mkdtempSync(join(dir, 'terminal-'));
    await verifyTerminal(prepareHost(terminalDir), (mode, run) => withHost(mode, run, { directory: terminalDir, graceful: true }));
    const commandsDir = mkdtempSync(join(dir, 'commands-'));
    await verifyCommands(prepareHost(commandsDir), (mode, run) => withHost(mode, run, { directory: commandsDir, graceful: true }));
    const supportDir = mkdtempSync(join(dir, 'support-'));
    const supportRoot = prepareHost(supportDir);
    stageStatic(supportDir);
    await verifySupport(supportRoot, (mode, run) => withHost(mode, run, { directory: supportDir, graceful: true }),
      url => browser(url, 'support'));
    const recoveryDir = mkdtempSync(join(dir, 'recovery-'));
    const recoveryRoot = prepareHost(recoveryDir);
    stageStatic(recoveryDir);
    await verifyRecovery(recoveryRoot, (mode, run) => withHost(mode, run, { directory: recoveryDir, graceful: true }),
      url => browser(url, 'recovery'));
  }
  const powerDir = mkdtempSync(join(dir, 'power-'));
  await verifyPower(prepareHost(powerDir), (mode, run) => withHost(mode, run, { directory: powerDir }));
  const assistantDir = mkdtempSync(join(dir, 'assistant-'));
  stageStatic(assistantDir);
  await checkAssistantHost(prepareHost(assistantDir), (mode, run) => withHost(mode, run, { directory: assistantDir }));
  const diagDir = mkdtempSync(join(dir, 'diagnostics-'));
  await verifyDiagnostics(prepareHost(diagDir), (mode, run) => withHost(mode, run, { directory: diagDir }));
  const sshDir = mkdtempSync(join(dir, 'ssh-'));
  await verifySshKeys(prepareHost(sshDir), (mode, run) => withHost(mode, run, { directory: sshDir }));
  const obdDir = mkdtempSync(join(dir, 'obd-'));
  await verifyObd(prepareHost(obdDir), (mode, run) => withHost(mode, run, { directory: obdDir }));
  const recordingsDir = mkdtempSync(join(dir, 'recordings-'));
  await verifyRecordings(prepareHost(recordingsDir), (mode, run) => withHost(mode, run, { directory: recordingsDir }));
  const uploadDir = mkdtempSync(join(dir, 'upload-'));
  await verifyUpload(prepareHost(uploadDir), (mode, run) => withHost(mode, run, { directory: uploadDir }));
  const driveDir = mkdtempSync(join(dir, 'drive-tools-'));
  await verifyDriveTools(prepareHost(driveDir), (mode, run) => withHost(mode, run, { directory: driveDir }));
  const destinationDir = mkdtempSync(join(dir, 'destination-'));
  await verifyDestination(prepareHost(destinationDir), (mode, run) => withHost(mode, run, { directory: destinationDir }));
  const mapboxDir = mkdtempSync(join(dir, 'mapbox-'));
  const mapboxFixture = prepareHost(mapboxDir);
  await verifyMapbox(mapboxFixture, (mode, run) => withHost(mode, run, { directory: mapboxDir }));
  stageStatic(mapboxDir);
  writeFileSync(join(mapboxFixture, 'params/d/CarName'), 'MOCK');
  writeFileSync(join(mapboxFixture, 'params/d/ClusterNaviMapType'), '0');
  writeFileSync(join(mapboxFixture, 'params/d/ClusterNaviMapTheme'), '1');
  await withHost('full', (_, url) => browser(url, 'maps'), { directory: mapboxDir });
  await withHost('full', async (api, url) => {
    // A writable host without the explicit PTY fixture must stay disabled.
    await api('terminal/status', 'GET', undefined, 503);
    assert.ok(!(await api('capabilities')).supported_features.includes('support_stream'));
    const checkout = join(root, 'checkout');
    const before = snapshot(checkout);
    // Keep one host and ledger, but give each browser suite its own process deadline.
    await discover(url, android);
    await browser(url, 'settings');
    await browser(url, 'check');
    await verifyModels(root, api, url);
    assert.deepEqual(snapshot(checkout), before);
    const checked = await api('system/update');
    await android(url, 'available');
    assert.equal(checked.pending_count, 1);
    assert.equal(checked.target, git('rev-parse', 'release'));
    const { job_id } = await api('system/update/jobs', 'POST', install(checked), 202);
    const installed = await api('system/update?after_change=true');
    assert.equal(installed.head, checked.target);
    await android(url, 'installed');
    console.log('Android discovery, device label, backup and voice update decisions passed');
    assert.equal((await api('jobs/' + job_id)).status, 'succeeded');
    await browser(url, 'switch');
    assert.equal(git('-C', '../checkout', 'rev-parse', 'HEAD'), git('rev-parse', 'preview'));
  }, { relay: true });
  boot();
  const saved = snapshot();
  await withHost('read', async (api, url) => {
    await browser(url, 'restart');
    const library = await api('system/models');
    assert.equal(library.gpu.retry_pending, true);
    assert.notEqual(library.internal.pending, library.internal.current);
    assert.equal(library.internal.pending, JSON.parse(readFileSync(join(root, 'models/internal-selection.json'))).selected);
    assert.equal((await api('system/update')).head, git('rev-parse', 'preview'));
    const jobs = (await api('jobs')).jobs;
    assert.deepEqual(jobs.map(row => row.status).sort(), ['interrupted', 'succeeded', 'succeeded', 'succeeded']);
    assert.equal(jobs.filter(row => row.kind === 'git_update' && row.status === 'succeeded').length, 2);
    const data = await api('settings/snapshot');
    assert.equal(data.values[brightness], 42);
    assert.deepEqual(data.favorites, [brightness]);
    assert.equal(data.is_metric, false);
    assert.equal((await api('device/vehicle')).selected, ev6);
    assert.equal((await api('settings/audit')).comparison, 'incompatible');
    assert.equal((await api('settings/profiles')).profiles.length, 2);
    assert.equal((await api('web-settings')).web_language, 'ko');
    assert.deepEqual(await api('system/update/policy'), policy);
    const file = JSON.parse(readFileSync(settings, 'utf8'));
    assert.equal(file.keep, 'preserved');
    assert.ok(!('web_upload_url' in file || 'toss_upload_url' in file));
    assert.deepEqual(await api('web-settings/upload'), { stored: false });
    assert.deepEqual(await api('web-settings'), {
      web_language: 'ko', web_sound_enabled: true, web_sound_volume: '0.65',
      vision_display_mode: 'crop', replay_hud_visible: true, replay_insights_tab: 'graphs',
      drive_hud_visible: true, carrot_navi_split_ratio: '0.70', carrot_navi_vertical_split_ratio: '0.50',
      carrot_navi_horizontal_mode: 'split', carrot_navi_horizontal_area_1: 'vision', carrot_navi_horizontal_area_2: 'navigation',
      carrot_navi_vertical_mode: 'split', carrot_navi_vertical_area_1: 'vision', carrot_navi_vertical_area_2: 'navigation',
      support_permission_mode: 'approve_each', support_ttl_seconds: '1800', support_command_timeout_seconds: '30',
    });
  });
  assert.deepEqual(snapshot(), saved);
  console.log('Integrated host passed, Git job and settings persisted after restart');
} finally {
  rmSync(dir, { recursive: true, force: true });
}
