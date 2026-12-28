import assert from 'node:assert/strict';
import { existsSync, readFileSync, unlinkSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const kia = 'Kia EV6 (with HDA II) 2022-24';
const toyota = 'Toyota Camry 2018-20';
const unknown = 'Unknown Model 2099';
const brightness = 'ShowCustomBrightness';
// Manager's params_keys.h defaults, including the generic training flag.
const defaults = {
  CarSelected3: 'MOCK', CanfdHDA2: 0, CompletedTrainingVersion: '0.2.0', IsMetric: 1, [brightness]: 100,
  HyundaiCameraSCC: 0, SpeedFromPCM: 2, DriverMonitoringMode: 0, EnableRadarTracks: 0,
  EnableCornerRadar: 0, AutoCruiseControl: 0, AutoEngage: 0,
};
const stock = {
  HyundaiCameraSCC: 0, SpeedFromPCM: 2, DriverMonitoringMode: 0, EnableRadarTracks: 0,
  EnableCornerRadar: 0, AutoCruiseControl: 0, AutoEngage: 2,
};
const camera = { ...stock, HyundaiCameraSCC: 1, SpeedFromPCM: 0, AutoCruiseControl: 1 };
const radar = { ...camera, EnableCornerRadar: 1 };
const state = api => api('intro/state');
const complete = (api, { revision }, setup, status) =>
  api('intro/complete', 'POST', { expected_revision: revision, setup }, status);

function checkResult(result, keys, incomplete = false) {
  assert.deepEqual({ ...result, applied: result.applied.toSorted() }, { applied: keys.toSorted(), failed: [], incomplete });
}

async function completed(api, reason) {
  const saved = await state(api);
  assert.equal(saved.completed, true);
  assert.equal(saved.should_show, false);
  assert.equal(saved.reason, reason);
  assert.ok(Number.isInteger(saved.completed_at) && saved.completed_at > 0);
  assert.match(saved.revision, /.+/);
  return saved;
}

export async function verifyIntro(root, runHost, snapshot) {
  const dir = join(root, 'params/d');
  const marker = join(root, 'data/state/intro.json');
  const put = (name, value) => writeFileSync(join(dir, name), String(value));
  for (const [name, value] of Object.entries(defaults)) put(name, value);
  put('SupportedCars', [kia, toyota, unknown, ''].join('\n'));
  function check(values) {
    for (const [key, value] of Object.entries(values)) {
      assert.equal(readFileSync(join(dir, key), 'utf8'), String(value), key);
    }
  }

  let saved, first;
  await runHost(async api => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['intro_state', 'complete_intro']) assert.ok(features.includes(name), name);
    const fresh = await state(api);
    assert.match(fresh.revision, /.+/);
    assert.deepEqual(fresh, {
      completed: false, completed_at: 0, should_show: true, reason: 'fresh_install', revision: fresh.revision,
    });
    const { version } = await api('device/vehicle');
    first = { kind: 'new', vehicle: { name: kia, version }, preset: 'radar_long', hda: true };
    const before = snapshot(dir);
    for (const invalid of [
      { kind: 'skip', vehicle: first.vehicle },
      { ...first, preset: 'unsupported' }, { ...first, hda: undefined },
      { ...first, vehicle: { name: toyota, version } }, { ...first, vehicle: { name: unknown, version } },
    ]) {
      assert.equal((await complete(api, fresh, invalid, 400)).code, 'INVALID_REQUEST');
    }
    assert.deepEqual(snapshot(dir), before);
    put(brightness, 37);
    const existing = await state(api);
    assert.equal(existing.should_show, false);
    assert.equal(existing.completed, false);
    assert.equal(existing.reason, 'setting_changed');
    assert.notEqual(existing.revision, fresh.revision);
    assert.equal((await complete(api, fresh, first, 409)).code, 'CONFLICT');
    assert.ok(!existsSync(marker));
    check({ ...defaults, [brightness]: 37 });

    put(brightness, defaults[brightness]);
    // A missing native value has no version. Do not start the other writes.
    unlinkSync(join(dir, 'AutoEngage'));
    const missing = snapshot(dir);
    await complete(api, await state(api), first, 503);
    assert.deepEqual(snapshot(dir), missing);
    assert.ok(!existsSync(marker));
    put('AutoEngage', defaults.AutoEngage);
    const current = await state(api);
    assert.equal(current.should_show, true);
    const expected = { CarSelected3: kia, CanfdHDA2: 1, ...radar };
    checkResult(await complete(api, current, first), Object.keys(expected));
    check(expected);
    saved = await completed(api, 'user_finished');
    assert.notEqual(saved.revision, current.revision);
    assert.equal((await complete(api, current, first, 409)).code, 'CONFLICT');
  });

  await runHost(async api => {
    assert.deepEqual(await state(api), saved);
    // A reopened wizard still needs a current vehicle version.
    assert.equal((await complete(api, saved, first, 409)).code, 'CONFLICT');
    const before = snapshot(dir);
    for (const [name, preset, hda, controls] of [
      [toyota, 'camera_long', undefined, camera], [kia, 'stock', false, stock],
    ]) {
      const { version } = await api('device/vehicle');
      const setup = { kind: 'new', vehicle: { name, version }, preset, hda };
      const expected = { CarSelected3: name, ...controls };
      if (hda !== undefined) expected.CanfdHDA2 = Number(hda);
      checkResult(await complete(api, saved, setup), Object.keys(expected));
      check(expected);
      if (name === toyota) assert.deepEqual(snapshot(dir).CanfdHDA2, before.CanfdHDA2);
      saved = await completed(api, 'user_finished');
    }

    const original = snapshot(dir);
    const payload = JSON.stringify({ [brightness]: '42', AutoEngage: '0' });
    const plan = await api('system/backup/preview', 'POST', { payload });
    const backup = { payload, keys: [brightness], expected_revision: plan.revision };
    checkResult(await complete(api, saved, { kind: 'restore', backup }), backup.keys);
    check({ [brightness]: 42 });
    assert.deepEqual(await api('system/backup/previous'), { values: { [brightness]: '100' } });
    const restored = await completed(api, 'restored_file');
    // Retrying a completed set of writes must not replace the rollback copy.
    const same = JSON.stringify({ [brightness]: '42' });
    const comparison = await api('system/backup/preview', 'POST', { payload: same });
    const retryBackup = { payload: same, keys: [], expected_revision: comparison.revision };
    const retrySetup = { kind: 'restore', backup: retryBackup };
    await complete(api, restored, { kind: 'restore', backup: { ...backup, keys: [] } }, 409);
    assert.deepEqual(await state(api), restored);
    checkResult(await complete(api, restored, retrySetup), []);
    assert.deepEqual(await api('system/backup/previous'), { values: { [brightness]: '100' } });
    checkResult(await complete(api, await completed(api, 'restored_file'), { kind: 'skip' }), []);
    await completed(api, 'skipped');
    const after = snapshot(dir);
    delete original[brightness];
    delete after[brightness];
    assert.deepEqual(after, original);

    // A valid pending marker at the storage limit can be saved again,
    // but recording a completion timestamp would exceed the 64 KiB limit.
    const pending = { version: 1, completed: false, completedAt: 0, reason: 'in_progress', pad: '' };
    pending.pad = 'x'.repeat(64 * 1024 - JSON.stringify(pending).length);
    writeFileSync(marker, JSON.stringify(pending));
    const vehicle = { name: kia, version: (await api('device/vehicle')).version };
    const error = await complete(api, await state(api), { ...first, vehicle }, 500);
    assert.equal(error.code, 'PARTIAL_FAILURE');
    const expected = { CarSelected3: kia, CanfdHDA2: 1, ...radar };
    checkResult(error.result, Object.keys(expected), true);
    check(expected);
    const retry = await state(api);
    assert.equal(retry.completed, false);
    assert.equal(retry.should_show, true);
  });
  console.log('Intro eligibility, presets, restart, selective restore, skip and failed completion passed');
}
