import assert from 'node:assert/strict';
import { closeSync, existsSync, mkdirSync, openSync, readFileSync, renameSync, symlinkSync, unlinkSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { prepareModels } from './models.mjs';

const preview = 'system/power/preview';
const apply = 'system/power/apply';
const features = ['preview_power', 'apply_power'];
const read = path => readFileSync(path, 'utf8');

async function conflict(api, path, body) {
  assert.equal((await api(path, 'POST', body, 409)).code, 'CONFLICT');
}

async function plan(api, action, count, skipped = 0) {
  const result = await api(preview, 'POST', { action });
  const { ticket } = result;
  assert.ok(typeof ticket === 'string' && ticket.length > 0);
  assert.deepEqual(result, { action, ticket, count, skipped });
  return result;
}

async function commit(api, { action, ticket, count, skipped }, requested) {
  const receipt = await api(apply, 'POST', { action, ticket });
  assert.deepEqual(receipt, { action, count, skipped, applied: count, requested });
}

async function checkCleanup(root, api) {
  const clip = join(root, 'videos/clip.ts');
  const target = join(root, 'private.ts');
  const link = join(root, 'videos/link.ts');
  writeFileSync(clip, 'original');
  writeFileSync(target, 'protected');
  symlinkSync(target, link);
  const { action, ticket } = await plan(api, 'delete_videos', 1, 1);
  // The approved path and size still match, but a new file now occupies it.
  writeFileSync(join(root, 'incoming'), 'replaced');
  renameSync(join(root, 'incoming'), clip);
  await conflict(api, apply, { action, ticket });
  assert.equal(read(clip), 'replaced');
  await commit(api, await plan(api, action, 1, 1), false);
  assert.ok(!existsSync(clip));
  assert.equal(read(link), 'protected');

  const segment = join(root, 'realdata/00000001--aaaaaaaaaa--0');
  const active = join(root, 'realdata/00000001--aaaaaaaaaa--1');
  const interrupted = join(root, 'realdata/00000001--aaaaaaaaaa--2');
  for (const directory of [segment, active, interrupted]) {
    mkdirSync(directory);
    writeFileSync(join(directory, 'rlog.zst'), 'log');
  }
  for (const directory of [active, interrupted]) writeFileSync(join(directory, 'rlog.lock'), '');
  const logger = openSync(join(active, 'rlog.zst'), 'a');
  try {
    await commit(api, await plan(api, 'delete_logs', 2, 1), false);
  } finally {
    closeSync(logger);
  }
  assert.ok(!existsSync(segment));
  assert.ok(!existsSync(interrupted));
  assert.equal(read(join(active, 'rlog.zst')), 'log');
  assert.ok(existsSync(join(active, 'rlog.lock')));
}

async function checkDefaults(param, api) {
  const brightness = param('ShowCustomBrightness');
  const language = param('SoundLanguageSetting');
  writeFileSync(brightness, '37');
  writeFileSync(language, 'ko');
  writeFileSync(param('CarName'), 'MOCK');
  writeFileSync(param('DriverMonitoringEnabled'), '1');
  writeFileSync(param('PathOffset'), 'bad');
  const { action, ticket } = await plan(api, 'reset_settings', 2, 1);
  writeFileSync(brightness, '38');
  await conflict(api, apply, { action, ticket });
  assert.equal(read(brightness), '38');
  assert.equal(read(language), 'ko');
  await commit(api, await plan(api, action, 2, 1), false);
  assert.equal(read(brightness), '100');
  assert.equal(read(language), 'auto');
  assert.equal(read(param('CarName')), 'MOCK');
  assert.equal(read(param('DriverMonitoringEnabled')), '1');
  assert.equal(read(param('PathOffset')), 'bad');
}

async function checkCompile(root, param, api) {
  const gpu = join(root, 'power/gpu-present');
  const status = join(root, 'models/status.json');
  const reboot = param('DoReboot');
  const { active } = JSON.parse(read(join(root, 'models/state.json')));
  writeFileSync(gpu, '1');
  // The model fixture starts with a rejected installation.
  await conflict(api, preview, { action: 'compile_restart' });
  renameSync(join(root, 'models/precompiled'), join(root, 'old-installation'));
  const { action, ticket } = await plan(api, 'compile_restart', 2);
  writeFileSync(gpu, '0');
  await conflict(api, apply, { action, ticket });
  assert.ok(!existsSync(status) && !existsSync(reboot));
  writeFileSync(gpu, '1');
  await commit(api, await plan(api, action, 2), true);
  const saved = JSON.parse(read(status));
  assert.equal(saved.state, 'waiting_for_ignition');
  assert.equal(saved.sha256, active.sha256);
  assert.equal(read(reboot), '1');
  unlinkSync(reboot);
}

async function checkGpu(root, param, api) {
  const action = 'restart_gpu';
  const cycle = param('OnroadCycleRequested');
  const failed = param('UsbGpuStartupFailed');
  writeFileSync(join(root, 'power/gpu-present'), '1');
  writeFileSync(param('UsbGpuPresent'), '1');
  // Without the ignition nothing runs on a USB GPU.
  await plan(api, action, 0);
  writeFileSync(param('IsOnroad'), '1');
  writeFileSync(failed, '1');
  await commit(api, await plan(api, action, 2), true);
  assert.equal(read(cycle), '1');
  assert.ok(!existsSync(failed));
  assert.equal(read(param('DoReboot')), '0');
  unlinkSync(cycle);
  writeFileSync(param('IsEngaged'), '1');
  await conflict(api, preview, { action });
  writeFileSync(param('IsEngaged'), '0');
  writeFileSync(param('IsOnroad'), '0');
}

async function checkCalibration(root, param, api) {
  const action = 'reset_camera_calibration';
  const reboot = param('DoReboot');
  const cycle = param('OnroadCycleRequested');
  const camera = param('CalibrationParams');
  const temp = join(root, 'params/d_tmp');
  const cached = join(temp, 'CalibrationParams');
  const siblings = ['LiveTorqueParameters', 'LiveParameters', 'LiveParametersV2', 'LiveDelay'];
  for (const key of siblings) writeFileSync(param(key), key);

  async function reset(count) {
    await commit(api, await plan(api, action, count), true);
    assert.ok(!existsSync(camera) && !existsSync(cached) && !existsSync(cycle));
    for (const key of siblings) assert.equal(read(param(key)), key);
    assert.equal(read(reboot), '1');
    writeFileSync(reboot, '0');
  }

  writeFileSync(camera, 'current');
  await reset(2);
  assert.ok(!existsSync(temp));
  mkdirSync(temp);
  writeFileSync(join(temp, 'LiveParameters'), 'cached sibling');
  writeFileSync(camera, 'current');
  writeFileSync(cached, 'pending');
  const { ticket } = await plan(api, action, 3);
  await conflict(api, apply, { action: 'reset_calibration', ticket });
  assert.deepEqual([read(camera), read(cached), read(reboot)], ['current', 'pending', '0']);

  const stale = await plan(api, action, 3);
  writeFileSync(cached, 'changed');
  await conflict(api, apply, { action, ticket: stale.ticket });
  assert.deepEqual([read(camera), read(cached), read(reboot)], ['current', 'changed', '0']);
  await reset(3);
  writeFileSync(cached, 'pending');
  await reset(2);
  await reset(1);
  assert.equal(read(join(temp, 'LiveParameters')), 'cached sibling');

  // The stock reset clears all five active keys and requests an onroad cycle.
  writeFileSync(camera, 'current');
  writeFileSync(cached, 'pending');
  const learned = ['CalibrationParams', ...siblings];
  await commit(api, await plan(api, 'reset_calibration', learned.length + 2), true);
  for (const key of learned) assert.ok(!existsSync(param(key)), key);
  assert.equal(read(cached), 'pending');
  assert.equal(read(cycle), '1');
  assert.equal(read(reboot), '1');
  writeFileSync(reboot, '0');
  writeFileSync(cycle, '0');
}

async function checkRequests(root, param, api) {
  const reboot = param('DoReboot');
  const shutdown = param('DoShutdown');
  const stale = await plan(api, 'reboot', 1);
  const next = await plan(api, 'shutdown', 1);
  assert.notEqual(stale.ticket, next.ticket);
  await conflict(api, apply, { action: stale.action, ticket: stale.ticket });
  await conflict(api, apply, { action: 'reboot', ticket: next.ticket });
  const { action, ticket } = await plan(api, 'shutdown', 1);
  writeFileSync(param('IsEngaged'), '1');
  await conflict(api, apply, { action, ticket });
  await conflict(api, preview, { action: 'shutdown' });
  assert.ok(!existsSync(reboot) && !existsSync(shutdown));
  // Only the plain reboot is left to the user at any time.
  await commit(api, await plan(api, 'reboot', 1), true);
  assert.equal(read(reboot), '1');
  writeFileSync(reboot, '0');
  writeFileSync(param('IsEngaged'), '0');

  // Only this fixture stands in for manager and clears consumed requests.
  for (const [name, flag] of [['reboot', reboot], ['shutdown', shutdown], ['uninstall', param('DoUninstall')]]) {
    const request = await plan(api, name, 1);
    await commit(api, request, true);
    assert.equal(read(flag), '1');
    writeFileSync(flag, '0');
    await conflict(api, apply, { action: name, ticket: request.ticket });
    assert.equal(read(flag), '0');
  }
  await checkGpu(root, param, api);
  await checkCalibration(root, param, api);

  const marker = join(root, 'data/rebuild_all.request');
  const rebuild = await plan(api, 'rebuild_all', 2);
  assert.ok(!existsSync(marker));
  await commit(api, rebuild, true);
  assert.match(read(marker), /^\d+\.\d+\n$/);
  assert.equal(read(reboot), '1');
  writeFileSync(reboot, '0');
  await conflict(api, preview, { action: 'rebuild_all' });
}

export async function verifyPower(root, host) {
  const param = name => join(root, 'params/d', name);
  for (const folder of ['power', 'videos', 'realdata']) mkdirSync(join(root, folder));
  writeFileSync(param('IsEngaged'), '0');
  await host('read', async api => {
    const enabled = (await api('capabilities')).supported_features;
    for (const name of features) assert.ok(!enabled.includes(name), name);
    await api(preview, 'POST', { action: 'reboot' }, 503);
    await api(apply, 'POST', { action: 'reboot', ticket: '0'.repeat(32) }, 503);
  });
  prepareModels(root);
  for (const key of ['UsbGpuLoading', 'UsbGpuActive']) writeFileSync(param(key), '0');
  await host('full', async api => {
    const enabled = (await api('capabilities')).supported_features;
    for (const name of features) assert.ok(enabled.includes(name), name);
    for (const [path, body] of [
      [preview, { action: 'unknown' }], [preview, { action: 'delete_logs', path: 'other' }], [apply, { action: 'reboot' }],
    ]) {
      assert.equal((await api(path, 'POST', body, 400)).code, 'INVALID_REQUEST');
    }
    await checkCleanup(root, api);
    writeFileSync(param('IsOffroad'), '1');
    writeFileSync(param('IsOnroad'), '0');
    await checkDefaults(param, api);
    await checkCompile(root, param, api);
    await checkRequests(root, param, api);
  });
}
