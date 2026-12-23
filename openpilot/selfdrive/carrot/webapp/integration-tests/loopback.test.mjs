import assert from 'node:assert/strict';
import { spawn, spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { mkdtempSync, readdirSync, readFileSync, rmSync, unlinkSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { createInterface } from 'node:readline';
import test from 'node:test';

const windows = process.platform === 'win32';
const bundle = process.env.CARROT_WEB_TEST_PACKAGE;
const binary = resolve(bundle || 'target/release', windows ? 'carrot-web.exe' : 'carrot-web');
const buildId = process.env.CARROT_WEB_BUILD_ID ?? 'local';
const timeout = 5_000;
const spec = JSON.parse(readFileSync(new URL('../schemas/openapi.json', import.meta.url), 'utf8'));
const operations = Object.values(spec.paths).flatMap(path => Object.values(path).map(op => op.operationId));

function expectRejected(cwd, ...args) {
  const result = spawnSync(binary, args, { cwd, timeout, encoding: 'utf8' });
  assert.ifError(result.error);
  assert.equal(result.status, 1, result.stderr);
  assert.equal(result.stdout, '');
}

async function exercise(cwd, port, signal) {
  const args = ['--port', String(port)];
  if (port) args.push('--host', '127.0.0.1', '--settings', resolve('../../carrot_settings.json'));
  const supervised = process.platform === 'linux' && !port;
  const env = { ...process.env };
  if (supervised) {
    args.unshift('supervise');
    env.CARROT_WEB_LOCK_FILE = join(cwd, 'web.lock');
    env.CARROT_WEB_PID_FILE = join(cwd, 'web.pid');
    // A live unrelated process must never suppress startup.
    writeFileSync(env.CARROT_WEB_PID_FILE, String(process.pid));
  }
  const child = spawn(binary, args, { cwd, env, stdio: ['ignore', 'pipe', 'inherit'] });
  const lines = createInterface({ input: child.stdout });
  try {
    const [line] = await once(lines, 'line', { signal: AbortSignal.timeout(timeout) });
    assert.match(line, /^listening http:\/\/127\.0\.0\.1:\d+$/);
    const base = new URL(line.slice('listening '.length));
    if (port) assert.equal(Number(base.port), port);
    if (supervised) {
      const contender = spawnSync(binary, args, { cwd, env, timeout, encoding: 'utf8' });
      assert.ifError(contender.error);
      assert.equal(contender.status, 0, contender.stderr);
      assert.equal(contender.stdout, '');
      assert.equal(readFileSync(env.CARROT_WEB_PID_FILE, 'utf8').trim(), String(child.pid));
    }
    const request = (path, method = 'GET') => fetch(new URL(path, base), {
      method, redirect: 'error', headers: { 'x-request-id': 'untrusted' }, signal: AbortSignal.timeout(timeout),
    });
    const health = '/api/v1/health';
    const response = await request(health);
    assert.equal(response.status, 200);
    assert.equal(response.headers.get('cache-control'), 'no-store');
    assert.deepEqual(await response.json(), { server_build_id: buildId });
    const meta = await request('/api/v1/capabilities');
    assert.equal(meta.status, 200);
    assert.equal(meta.headers.get('cache-control'), 'no-store');
    const { protocol_version, server_build_id, supported_features } = await meta.json();
    assert.equal(protocol_version, Number(spec.info.version.split('.')[0]));
    assert.equal(server_build_id, buildId);
    // Standalone preflight has no device storage or assistant relay configured.
    const detached = ['read_dashcam_routes', 'read_dashcam_segments', 'read_dashcam_recent', 'mark_dashcam_recent',
      'dashcam_thumbnail', 'dashcam_preview', 'read_dashcam_sources', 'read_dashcam_file',
      'read_screen_recordings', 'read_screen_recording_info', 'screen_recording_thumbnail',
      'play_screen_recording', 'download_screen_recording', 'delete_screen_recording',
      'preview_dashcam_download', 'download_dashcam',
      'preview_log_upload', 'start_log_upload', 'read_log_upload', 'retry_log_upload',
      'obd_status', 'watch_obd_ecu', 'request_obd_read',
      'bluetooth_status', 'change_bluetooth', 'terminal_status', 'terminal_stream', 'support_stream',
      'assistant_connection', 'assistant_proof', 'assistant_move',
      'assistant_settings', 'assistant_tools', 'assistant_drive',
      'read_upload_target', 'update_upload_target', 'test_upload_target',
      'read_camera_status', 'control_camera_test', 'create_camera_report', 'send_camera_report',
      'read_sound_config', 'read_sound_asset', 'request_recording',
      'read_destination', 'save_destination', 'search_destination', 'navigation_preview',
      'preview_power', 'apply_power',
      'run_diagnostic', 'heartbeat_status', 'diagnostic_report', 'egpu_report', 'capture_tmux', 'save_tmux', 'send_tmux', 'read_clock', 'sync_clock',
      'read_ssh_keys', 'preview_ssh_keys', 'change_ssh_keys',
      'read_mapbox', 'save_mapbox', 'check_mapbox',
      'navi_state', 'navi_media', 'navi_status', 'navi_diagnostic', 'create_drive_stream', 'read_preferences', 'update_preferences', 'read_upload_preference', 'reset_upload_preference',
      'update_setting', 'update_setting_unit', 'import_setting_units',
      'settings_audit', 'save_settings_baseline', 'set_setting_favorite',
      'setting_profiles', 'preview_setting_profile', 'manage_setting_profile', 'apply_setting_profile',
      'setting_popular_values', 'refresh_setting_popular_values',
      'get_stock_settings', 'update_stock_setting', 'get_stock_network', 'get_guide_page',
      'intro_state', 'complete_intro', 'vehicle_selection', 'select_vehicle', 'system_status', 'get_models', 'select_model', 'retry_model',
      'download_backup', 'get_backup_qr', 'preview_backup', 'previous_backup', 'restore_backup',
      'update_status', 'check_update',
      'commit_history', 'apply_update', 'submit_update', 'update_policy', 'save_update_policy'];
    for (const name of detached) assert.ok(operations.includes(name));
    assert.deepEqual([...supported_features].sort(), operations.filter(name => !detached.includes(name)).sort());
    // The Android probe detects the product even before a source is attached.
    const navi = await request('/api/carrot_navi/capabilities');
    assert.equal(navi.status, 200);
    const capabilities = await navi.text();
    assert.ok(Buffer.byteLength(capabilities) <= 16 * 1024);
    assert.equal(JSON.parse(capabilities).feature, 'carrotNavi');
    assert.equal(JSON.parse(capabilities).ok, true);
    assert.equal((await request('/api/v1/navi/status')).status, 503);
    assert.equal((await request('/api/v1/bluetooth')).status, 503);
    for (const part of ['clock', 'egpu', 'report']) {
      assert.equal((await request('/api/v1/diagnostics/' + part)).status, 503);
    }
    assert.equal((await request('/api/v1/obd')).status, 503);
    assert.equal((await request('/api/v1/ssh-keys')).status, 503);
    const snapshot = await request('/api/v1/settings/snapshot');
    assert.equal(snapshot.status, 200);
    assert.equal(snapshot.headers.get('cache-control'), 'no-store');
    const settings = await snapshot.json();
    assert.equal(settings.vehicle_brand, null);
    assert.equal(settings.is_metric, null);
    assert.deepEqual(settings.values, {});
    assert.ok(!Object.hasOwn(settings, 'versions'));
    assert.ok(!Object.hasOwn(settings, 'favorites'));
    assert.ok(!Object.hasOwn(settings, 'unit_indices'));
    assert.ok(!settings.can_customize);
    assert.ok(settings.items.NNFF.search_only);
    assert.ok(settings.categories.some(category => category.id === 'ATC'));
    const ids = new Set();
    const checkId = res => {
      const id = res.headers.get('x-request-id');
      assert.match(id, /^\d+$/);
      assert.ok(!ids.has(id));
      ids.add(id);
      return id;
    };
    checkId(response);
    checkId(meta);
    const jobs = await request('/api/v1/jobs');
    assert.equal(jobs.status, 200);
    assert.equal(jobs.headers.get('www-authenticate'), null);
    assert.equal(jobs.headers.get('set-cookie'), null);
    assert.deepEqual((await jobs.json()).jobs, []);
    checkId(jobs);
    if (bundle) {
      const entry = await (await request('/')).text();
      assert.ok(Buffer.byteLength(entry) <= 64 * 1024);
      assert.match(entry, /<title>CarrotPilot<\/title>/);
      assert.ok(entry.includes('carrotAssetManifest'));
      for (const [path, file] of [['/settings', 'index.html'], ['/intro', 'intro.html']]) {
        const res = await request(path);
        assert.equal(res.status, 200);
        assert.equal(await res.text(), readFileSync(join(bundle, 'static', file), 'utf8'));
      }
    }
    assert.ok(!Object.hasOwn(spec.paths, '/api/v1/session'));
    assert.ok(!spec.components.securitySchemes);
    for (const [path, method, status, code, allowed = 'GET'] of [
      ['/api/v1/session', 'GET', 404, 'NOT_FOUND'],
      ['/api/v1/session', 'DELETE', 404, 'NOT_FOUND'],
      [health, 'POST', 405, 'METHOD_NOT_ALLOWED'],
      ['/api/v1/capabilities', 'DELETE', 405, 'METHOD_NOT_ALLOWED'],
      ['/api/v1/settings/snapshot', 'PATCH', 405, 'METHOD_NOT_ALLOWED'],
      ['/api/v1/settings/unit', 'GET', 405, 'METHOD_NOT_ALLOWED', 'PATCH'],
      ['/api/v1/web-settings/upload', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/terminal/status', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/terminal/stream', 'GET', 403, 'FORBIDDEN'],
      ['/api/v1/support/stream', 'GET', 403, 'FORBIDDEN'],
      ['/api/v1/system/heartbeat', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/status', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/status', 'POST', 405, 'METHOD_NOT_ALLOWED'],
      ['/download/params_backup.json', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/backup', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/backup/qr', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/backup/preview', 'GET', 405, 'METHOD_NOT_ALLOWED', 'POST'],
      ['/api/v1/system/backup/previous', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/backup/restore', 'GET', 405, 'METHOD_NOT_ALLOWED', 'POST'],
      ['/api/v1/system/models', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/models/retry', 'GET', 405, 'METHOD_NOT_ALLOWED', 'POST'],
      ['/api/v1/system/update', 'GET', 503, 'UNAVAILABLE'],
      ['/api/v1/system/update/check', 'GET', 405, 'METHOD_NOT_ALLOWED', 'POST'],
      ['/api/v1/system/update/jobs', 'GET', 405, 'METHOD_NOT_ALLOWED', 'POST'],
      ['/api/v1/unknown?secret=private', 'GET', 404, 'NOT_FOUND'],
      ['/api/params_bulk?names=private', 'GET', 404, 'NOT_FOUND'],
    ]) {
      const res = await request(path, method);
      assert.equal(res.status, status);
      assert.equal(res.headers.get('cache-control'), 'no-store');
      if (status === 405) assert.ok(res.headers.get('allow').split(/,\s*/).includes(allowed));
      assert.equal(res.headers.get('content-type'), 'application/problem+json');
      assert.deepEqual(await res.json(), {
        type: 'about:blank', title: res.statusText, status, code, request_id: checkId(res),
      });
    }
    expectRejected(cwd, '--port', base.port);

    const exit = once(child, 'exit', { signal: AbortSignal.timeout(timeout) });
    assert.ok(child.kill(signal));
    const [code, reason] = await exit;
    // Windows terminates a child directly and cannot validate POSIX signal handling.
    if (!windows) assert.deepEqual([code, reason], [0, null]);
    if (supervised) {
      assert.deepEqual(readdirSync(cwd), ['web.lock']);
      unlinkSync(env.CARROT_WEB_LOCK_FILE);
    }
    return Number(base.port);
  } finally {
    lines.close();
    if (child.exitCode === null && !child.signalCode) child.kill('SIGKILL');
  }
}

test('empty state: loopback only, health, exclusive binding, shutdown and restart', async () => {
  const cwd = mkdtempSync(join(tmpdir(), 'carrot-web-'));
  try {
    expectRejected(cwd, '--host', '0.0.0.0');
    expectRejected(cwd, '--port', '65536');
    expectRejected(cwd, '--port', '0', '--port', '1');
    expectRejected(cwd, '--settings', join(cwd, 'missing.json'));
    const port = await exercise(cwd, 0, 'SIGTERM');
    await exercise(cwd, port, 'SIGINT');
    assert.deepEqual(readdirSync(cwd), []);
  } finally {
    // A failed assertion can leave the supervisor PID and lock in this test's private directory.
    rmSync(cwd, { recursive: true, force: true });
  }
});
