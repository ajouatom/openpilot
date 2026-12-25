// Every device source on a disposable root: present ones work, absent ones fail alone.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { once } from 'node:events';
import { existsSync, lstatSync, mkdirSync, readdirSync, readFileSync, rmSync, symlinkSync, unlinkSync, writeFileSync } from 'node:fs';
import { connect } from 'node:net';
import { join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';

const attached = [
  'update_policy', 'save_update_policy', 'get_stock_settings', 'update_stock_setting', 'vehicle_selection',
  'select_vehicle', 'intro_state', 'complete_intro', 'request_recording', 'read_mapbox', 'save_mapbox', 'check_mapbox',
  'read_ssh_keys', 'preview_ssh_keys', 'change_ssh_keys', 'read_destination', 'save_destination', 'search_destination',
  'navigation_preview', 'get_models', 'select_model', 'retry_model', 'egpu_report', 'preview_power', 'apply_power',
  'run_diagnostic', 'capture_tmux', 'save_tmux', 'send_tmux', 'read_clock', 'sync_clock',
  'obd_status', 'watch_obd_ecu', 'request_obd_read',
];
// Missing files here, or fixed device paths.
const absent = [
  'get_guide_page', 'read_sound_config', 'get_stock_network', 'bluetooth_status', 'change_bluetooth',
  'heartbeat_status', 'setting_popular_values', 'refresh_setting_popular_values',
  'terminal_status', 'terminal_stream', 'run_terminal_command', 'assistant_connection', 'assistant_settings',
  'assistant_tools', 'assistant_drive', 'assistant_proof', 'assistant_move', 'export_steering_summary',
  'pair_device',
];
export const live = [
  'navi_state', 'navi_media', 'navi_status', 'navi_diagnostic', 'road_video', 'driver_camera',
  'read_camera_status', 'control_camera_test', 'create_camera_report',
];

export function deviceFixture(work) {
  const root = join(work, 'data/carrot');
  const param = name => join(work, 'data/params/d', name);
  const read = path => readFileSync(path, 'utf8');
  const lock = join(work, 'carrot_web_maintenance.lock');
  const held = () => spawnSync('flock', ['-n', lock, 'true']).status === 1;
  mkdirSync(join(root, 'diagnostics'), { recursive: true });
  writeFileSync(join(root, 'diagnostics/uptime.txt'), 'up 3 minutes');
  writeFileSync(param('IsLdwEnabled'), '1');

  async function check(api, features) {
    for (const name of attached) assert.ok(features.has(name), name);
    for (const name of [...absent, ...live]) assert.ok(!features.has(name), name);
    assert.ok(held(), 'background work owner');

    const policy = await api('system/update/policy');
    assert.equal(policy.auto_update_git_pull, false);
    const patch = (expected, value) => ({ auto_update_git_pull: { expected, value } });
    assert.equal((await api('system/update/policy', 'PATCH', patch(false, true))).auto_update_git_pull, true);
    await api('system/update/policy', 'PATCH', patch(false, true), 409);
    assert.equal((await api('system/update/policy', 'PATCH', patch(true, false))).auto_update_git_pull, false);

    const warning = async () => (await api('device/settings')).controls.find(row => row.key === 'IsLdwEnabled');
    const initial = await warning();
    assert.equal(initial.value, '1');
    const change = { key: 'IsLdwEnabled', value: '0', version: initial.version, confirmed: false };
    await api('device/settings', 'PATCH', change);
    assert.equal(read(param('IsLdwEnabled')), '0');
    await api('device/settings', 'PATCH', change, 409);
    await api('device/settings', 'PATCH', { ...change, value: '1', version: (await warning()).version });
    assert.equal(read(param('IsLdwEnabled')), '1');

    // The request reaches the manager's Param of this root, nothing else.
    // An unknown engagement is never read as disengaged.
    await api('system/power/preview', 'POST', { action: 'shutdown' }, 503);
    writeFileSync(param('IsEngaged'), '0');
    const plan = await api('system/power/preview', 'POST', { action: 'reboot' });
    assert.ok(!existsSync(param('DoReboot')));
    const receipt = await api('system/power/apply', 'POST', { action: 'reboot', ticket: plan.ticket });
    assert.equal(receipt.requested, true);
    assert.equal(read(param('DoReboot')), '1');
    unlinkSync(param('DoReboot'));

    const report = await api('diagnostics/console', 'POST', { command: 'uptime' });
    assert.equal(report.content, 'up 3 minutes');

    // No catalog, daemon, shared directory, relay or remaining capture.
    await api('system/models', 'GET', undefined, 503);
    await api('diagnostics/console', 'POST', { command: 'memory' }, 503);
    await api('navigation/destination', 'GET', undefined, 503);
    // Shared-memory Params hold the live destination and GPS fix, under a link as on the device.
    const shared = join(work, 'dev/shm/params');
    mkdirSync(join(shared, '.tmp_ABC123'), { recursive: true });
    symlinkSync(join(shared, '.tmp_ABC123'), join(shared, 'd'));
    writeFileSync(join(shared, '.lock'), '');
    const place = { latitude: 37.5, longitude: 127, place_name: 'Shared memory' };
    writeFileSync(join(shared, 'd/NavDestinationTemporary'), JSON.stringify(place));
    assert.deepEqual((await api('navigation/destination')).destination, place);
    await api('settings/popular', 'GET', undefined, 503);
    await api('system/heartbeat', 'GET', undefined, 503);
    assert.equal((await api('health')).ok ?? true, true);
    await api('settings/snapshot');
  }

  async function checkRestart(api) {
    assert.equal((await api('system/update/policy')).auto_update_git_pull, false);
    assert.equal(read(param('IsLdwEnabled')), '1');
    assert.ok(!existsSync(param('DoReboot')));
  }

  async function checkRecovery(api) {
    const { supported_features } = await api('capabilities');
    const reads = new Set(['get_stock_settings', 'vehicle_selection', 'intro_state', 'read_mapbox', 'read_ssh_keys', 'update_policy']);
    for (const name of [...attached.filter(name => !reads.has(name)), ...absent, ...live]) {
      assert.ok(!supported_features.includes(name), name);
    }
    await api('system/power/preview', 'POST', { action: 'reboot' }, 503);
    assert.ok(!held(), 'recovery has no background work');
  }

  return { check, checkRestart, checkRecovery, held, lock };
}

const present = path => !!lstatSync(path, { throwIfNoEntry: false });
const alive = pid => existsSync('/proc/' + pid) && !readFileSync('/proc/' + pid + '/stat', 'utf8').includes(') Z ');

async function until(message, predicate, limit = 5000) {
  const end = performance.now() + limit;
  while (!await predicate()) {
    assert.ok(performance.now() < end, message);
    await delay(20);
  }
}

/// The switch, both collectors, a lost publisher, a crashed collector and a crashed web.
export async function exerciseLive({ work, base, children, exe, reply, start, client }) {
  const file = join(work, 'data/carrot/live-queue');
  const sockets = join(work, 'carrot_web_live');
  const slots = async expected => assert.equal(await reply('slots'), expected);
  const joined = async () => await reply('slots') === all && await reply('manager') === '1';
  const all = '1 1 1 1 1 1 1 1 1 1 1 1 1';
  const none = '0 0 0 0 0 0 0 0 0 0 0 0 0';
  const args = pid => readFileSync('/proc/' + pid + '/cmdline', 'utf8').split('\0').slice(1, -1);
  const collectors = pid => Object.fromEntries(children(pid).filter(child => exe(child).endsWith('/carrot-collector'))
    .map(child => [args(child)[0], Number(child)]));
  const status = async () => (await client(base)('system/status')).runtime;
  const reads = async () => {
    await reply('live');
    await until('no live reading', async () => (await status()).state === 'live');
    assert.equal((await status()).memory_usage_percent, 68);
  };

  await start(async (_, pid) => {
    const { supported_features } = await client(base)('capabilities');
    for (const name of live) assert.ok(!supported_features.includes(name), name);
    assert.deepEqual(children(pid), []);
    await slots(none);
    assert.equal(await reply('manager'), '0');
    assert.ok(!present(sockets));
  });

  rmSync(file);
  // The owner asked for the separate video service. Manager reads the same file.
  const transport = join(work, 'data/carrot/vision-transport');
  writeFileSync(transport, 'webrtc\n');
  await start(async (_, pid) => {
    const { supported_features } = await client(base)('capabilities');
    assert.ok(supported_features.includes('create_drive_stream') && !supported_features.includes('road_video'));
    await until('readers did not join', joined);
    assert.deepEqual(Object.keys(collectors(pid)).sort(), ['--navi', '--reattach']);
  }, 'external');
  rmSync(transport);
  let last;
  await start(async (_, pid, owner) => {
    const api = client(base);
    const { supported_features } = await api('capabilities');
    for (const name of live) assert.ok(supported_features.includes(name), name);
    await until('readers did not join', joined);
    const first = collectors(pid);
    assert.deepEqual(Object.keys(first).sort(), ['--navi', '--reattach', '--road']);
    assert.ok(!supported_features.includes('create_drive_stream'));
    assert.ok(args(first['--reattach']).includes('--manager-state'));
    await reads();
    assert.equal((await api('navi/status')).ok ?? true, true);

    // A publisher that starts again clears its readers. The same process rejoins.
    assert.equal(await reply('reap ' + first['--reattach']), 'reclaimed');
    await until('readers did not rejoin', joined);
    assert.deepEqual(collectors(pid), first);
    await reads();

    // A killed collector costs its readings, not the web. Its slots are cleared by hand.
    process.kill(first['--reattach'], 'SIGKILL');
    assert.equal(await reply('reap ' + first['--reattach']), 'reclaimed');
    await api('settings/snapshot');
    await until('collector was not replaced', () => {
      const next = collectors(pid)['--reattach'];
      return next && next !== first['--reattach'];
    });
    await until('replacement did not join', joined);
    await reads();

    // The web itself dies. Its collectors see the closed input and release their slots.
    const orphans = Object.values(collectors(pid));
    process.kill(Number(pid), 'SIGKILL');
    await until('orphaned collector', () => !orphans.some(alive));
    await until('web was not replaced', () => children(owner).some(child => child !== pid), 10000);
    const [replacement] = children(owner);
    await until('readers did not return', joined, 10000);
    await reads();
    last = Object.values(collectors(replacement));
    assert.equal(last.length, 3);

    // Neither an unfinished request nor an open stream may hold the shutdown.
    const { hostname, port } = new URL(base);
    const socket = connect(Number(port), hostname);
    socket.on('error', () => {});
    await once(socket, 'connect');
    socket.write('GET / HTTP/1.1\r\nHost: ' + hostname);
    const stream = new WebSocket(base.replace('http', 'ws') + '/api/v1/stream?topics=deviceState', { headers: { Origin: base } });
    await once(stream, 'open');
    return { limit: 2900 };
  }, 'external');
  await until('collector outlived the web', () => !last.some(alive));
  await slots(none);
  assert.equal(await reply('manager'), '0');
  assert.ok(!present(sockets));
  console.log('Device live readers: off switch, default on, all collectors, the earlier video service, lost publisher, collector and web crashes, bounded shutdown passed');
}

export function paramTimes(work) {
  const dir = join(work, 'data/params/d');
  return readdirSync(dir).sort().map(name => [name, lstatSync(join(dir, name), { bigint: true }).ctimeNs]);
}
