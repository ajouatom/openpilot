import assert from 'node:assert/strict';
import { readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const values = {
  UseWideCamera: 1, ShowModelView: 0, PathOffset: 0, SoundLanguageSetting: 'auto',
  SoundVolumeAdjust: 100, CruiseGapLevels: 3, LongTuningKpV: 100,
};

export function prepareSettings(root) {
  const params = {
    ...values, IsMetric: 1, CarName: 'MOCK', LongitudinalPersonalityMax: 3,
    DriverMonitoringEnabled: 1, CenterToFrontRatio: 0,
  };
  for (const [name, value] of Object.entries(params)) {
    writeFileSync(join(root, 'params/d', name), String(value));
  }
  writeFileSync(join(root, 'data/state/setting_unit_index.json'), JSON.stringify({ units: { SoundVolumeAdjust: 1 } }));
}

async function verifyUnits(root, api) {
  const file = join(root, 'data/state/setting_unit_index.json');
  const name = 'PathOffset';
  const change = (index, expected_index, status) => api('settings/unit', 'PATCH', { name, index, expected_index }, status);
  async function check(units) {
    assert.deepEqual(JSON.parse(readFileSync(file, 'utf8')).units, units);
    assert.deepEqual((await api('settings/snapshot')).unit_indices, units);
  }
  await check({ SoundVolumeAdjust: 1 });
  const migrate = (units, status) => api('settings/unit/import', 'POST', { units }, status);
  await migrate({ PathOffset: 1, UseWideCamera: 2 }, 400);
  await migrate({ PathOffset: 6 }, 400);
  await check({ SoundVolumeAdjust: 1 });
  const merged = { SoundVolumeAdjust: 1, PathOffset: 3 };
  assert.deepEqual(await migrate({ SoundVolumeAdjust: 4, PathOffset: 3 }), { units: merged });
  assert.deepEqual(await migrate({ PathOffset: 4 }), { units: { PathOffset: 3 } });
  await check(merged);
  await change(0, 3);
  // A different browser reset to ×1 while the first browser lost its receipt.
  assert.deepEqual(await migrate({ PathOffset: 3 }), { units: { PathOffset: 0 } });
  await check({ SoundVolumeAdjust: 1 });
  await api('settings/unit', 'PATCH', { name: 'UseWideCamera', index: 1, expected_index: 0 }, 400);
  assert.deepEqual(await change(2, 0), { name, index: 2 });
  assert.equal((await change(1, 0, 409)).code, 'CONFLICT');
  assert.equal((await change(6, 2, 400)).code, 'INVALID_REQUEST');
  await api('settings/unit', 'PATCH', { name, index: 0 }, 400);
  await check({ SoundVolumeAdjust: 1, PathOffset: 2 });
  assert.deepEqual(await change(0, 2), { name, index: 0 });
  await check({ SoundVolumeAdjust: 1 });
}

export async function verifySettings(root, api) {
  const param = name => join(root, 'params/d', name);
  const snapshot = () => api('settings/snapshot');
  const patch = (name, value, expected_version, status) =>
    api('settings/value', 'PATCH', { name, value, expected_version }, status);
  const features = (await api('capabilities')).supported_features;
  for (const name of ['update_setting', 'update_setting_unit']) assert.ok(features.includes(name), name);
  const initial = await snapshot();
  for (const [name, value] of Object.entries(values)) {
    assert.equal(initial.values[name], value, name);
    assert.ok(initial.versions[name], name);
  }
  assert.equal(initial.items.CruiseGapLevels.max, 3);
  assert.equal(initial.values.DriverMonitoringEnabled, 1);
  assert.equal(initial.versions.DriverMonitoringEnabled, undefined);
  await patch('DriverMonitoringEnabled', 0, initial.versions.UseWideCamera, 400);
  assert.equal(readFileSync(param('DriverMonitoringEnabled'), 'utf8'), '1');
  for (const [name, value] of [
    ['UseWideCamera', 2], ['ShowModelView', 4], ['CruiseGapLevels', 4], ['SoundVolumeAdjust', 1],
    ['PathOffset', -151], ['PathOffset', 1.5], ['PathOffset', '1'], ['PathOffset', false],
    ['SoundLanguageSetting', 1], ['SoundLanguageSetting', 'unknown'], ['CenterToFrontRatio', 30],
  ]) {
    assert.equal((await patch(name, value, initial.versions[name], 400)).code, 'INVALID_REQUEST');
  }
  await api('settings/value', 'PATCH', {
    name: 'PathOffset', value: 1, expected_version: initial.versions.PathOffset, extra: true,
  }, 400);
  assert.deepEqual((await snapshot()).versions, initial.versions);

  async function save(name, value, history_failed = false) {
    const before = await snapshot();
    const saved = await patch(name, value, before.versions[name]);
    const after = await snapshot();
    assert.equal(readFileSync(param(name), 'utf8'), String(value));
    assert.equal(after.values[name], value);
    assert.notEqual(after.versions[name], before.versions[name]);
    assert.deepEqual(saved, { name, value, version: after.versions[name], history_failed });
  }
  await save('UseWideCamera', 0);
  await save('ShowModelView', 2);
  await save('PathOffset', -12);
  await save('SoundLanguageSetting', 'ko');
  await save('SoundVolumeAdjust', 0); // Automatic default below the manual minimum.
  await save('CenterToFrontRatio', 31);
  await save('CenterToFrontRatio', 0);
  const recorded = await api('settings/history');
  assert.equal(recorded.check.broken_at, null);
  assert.ok(recorded.changes.some(row => row.name === 'SoundLanguageSetting' &&
    row.prev === 'auto' && row.next === 'ko' && row.source === 'web_ui'));
  assert.equal((await patch('PathOffset', 1, initial.versions.PathOffset, 409)).code, 'CONFLICT');
  await verifyUnits(root, api);

  // Both bytes display as level 3. Replacing the file with the automatic
  // setting must still invalidate the editor's old version.
  const manual = await snapshot();
  writeFileSync(param('CruiseGapLevels'), '0');
  assert.equal((await snapshot()).values.CruiseGapLevels, 3);
  await patch('CruiseGapLevels', 2, manual.versions.CruiseGapLevels, 409);
  assert.equal(readFileSync(param('CruiseGapLevels'), 'utf8'), '0');

  // Simulate external context changes while a client still has an open editor.
  const metric = await snapshot();
  writeFileSync(param('IsMetric'), '0');
  assert.equal((await patch('PathOffset', 1, metric.versions.PathOffset, 409)).code, 'CONFLICT');
  const imperial = await snapshot();
  assert.equal(imperial.is_metric, false);
  writeFileSync(param('CarName'), 'HYUNDAI_SONATA');
  assert.equal((await patch('LongTuningKpV', 105, imperial.versions.LongTuningKpV, 400)).code, 'INVALID_REQUEST');
  const sonata = await snapshot();
  assert.equal(sonata.vehicle_brand, 'hyundai');
  assert.ok(!Object.hasOwn(sonata.items, 'LongTuningKpV'));
  assert.ok(!Object.hasOwn(sonata.versions, 'LongTuningKpV'));
  writeFileSync(param('CarName'), 'KIA_EV6');
  assert.equal((await patch('PathOffset', 1, sonata.versions.PathOffset, 409)).code, 'CONFLICT');
  assert.equal(readFileSync(param('PathOffset'), 'utf8'), '-12');
  assert.equal(readFileSync(param('LongTuningKpV'), 'utf8'), '100');

  // A damaged history is set aside as it was, and the verified Params save is recorded in a new one.
  const history = join(root, 'data/state/param_changes.jsonl');
  writeFileSync(history, '{');
  await save('ShowModelView', 3);
  assert.equal(readFileSync(join(root, 'data/state/param_changes.damaged-1.jsonl'), 'utf8'), '{');
  const restarted = await api('settings/history');
  assert.deepEqual(restarted.changes.map(row => [row.name, row.next]), [['ShowModelView', 3]]);
  assert.equal(restarted.restarts.length, 1);
  assert.equal(restarted.check.broken_at, null);
  console.log('Catalog edits, stale context, step indices and history recovery passed');
}
