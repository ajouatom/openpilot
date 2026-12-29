import assert from 'node:assert/strict';
import { existsSync, readFileSync, renameSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const path = 'system/backup';
const preview = (api, payload) => api(path + '/preview', 'POST', { payload });
const restore = (api, payload, keys, expected_revision, status) =>
  api(path + '/restore', 'POST', { payload, keys, expected_revision }, status);
const previous = api => api(path + '/previous');
const success = applied => ({ applied, failed: [], incomplete: false });

export async function verifyRestore(root, runHost) {
  const param = name => join(root, 'params/d', name);
  const saved = join(root, 'data/state/params_before_restore.json');
  const original = { ShowCustomBrightness: '37', SoundLanguageSetting: 'auto' };
  const selected = { ShowCustomBrightness: '42', SoundLanguageSetting: 'ko' };
  const keys = Object.keys(selected);
  const counters = {
    RouteCount: '18', LastUpdateRouteCount: '18', UptimeOnroad: '300.5',
    UptimeOffroad: '240.25', LastUpdateUptimeOnroad: '300.5',
  };
  const untouched = { ...counters, CarName: 'MOCK', ShowModelView: '0', IsMetric: '1', DriverMonitoringEnabled: '1' };
  const payload = JSON.stringify({
    ...Object.fromEntries(Object.keys(counters).map(key => [key, '0'])),
    ...selected, ShowModelView: '2', IsMetric: '0', DriverMonitoringEnabled: '0',
    SoundVolumeAdjust: '75', PathOffset: '0',
  });
  for (const [name, value] of Object.entries({ ...original, ...untouched })) writeFileSync(param(name), value);
  function checkParams(expected) {
    for (const [name, value] of Object.entries({ ...expected, ...untouched })) {
      assert.equal(readFileSync(param(name), 'utf8'), value, name);
    }
    for (const name of ['SoundVolumeAdjust', 'PathOffset']) assert.ok(!existsSync(param(name)), name);
  }

  await runHost(async api => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['preview_backup', 'restore_backup', 'previous_backup']) assert.ok(features.includes(name), name);
    assert.deepEqual(await previous(api), { values: {} });
    const plan = await preview(api, payload);
    assert.match(plan.revision, /.+/);
    assert.deepEqual(plan.changes.map(row => [row.key, row.current, row.value]), [
      ['ShowCustomBrightness', '37', '42'], ['ShowModelView', '0', '2'], ['SoundLanguageSetting', 'auto', 'ko'],
    ]);
    assert.equal(plan.same, 1); // The missing PathOffset matches its typed default.
    assert.deepEqual(plan.skipped.sort(), ['DriverMonitoringEnabled', 'IsMetric', 'SoundVolumeAdjust', ...Object.keys(counters)].sort());
    for (const invalid of [Object.keys(counters), [], [keys[0], keys[0]], [...keys, 'IsMetric'], ['PathOffset'], ['Unknown']]) {
      assert.equal((await restore(api, payload, invalid, plan.revision, 400)).code, 'INVALID_REQUEST');
    }

    // A native Params put replaces the file even when the displayed value is unchanged.
    const replacement = join(root, 'params/replacement');
    writeFileSync(replacement, original.SoundLanguageSetting);
    renameSync(replacement, param('SoundLanguageSetting'));
    assert.equal((await restore(api, payload, keys, plan.revision, 409)).code, 'CONFLICT');
    assert.ok(!existsSync(saved));
    checkParams(original);

    const fresh = await preview(api, payload);
    assert.notEqual(fresh.revision, plan.revision);
    assert.deepEqual(await restore(api, payload, keys, fresh.revision), success(keys));
    checkParams(selected);
    assert.ok(existsSync(saved));
    assert.deepEqual(await previous(api), { values: original });
  });

  await runHost(async api => {
    const { values } = await previous(api);
    assert.deepEqual(values, original);
    const undo = JSON.stringify(values);
    const qr = await api(path + '/qr');
    const plan = await preview(api, undo);
    assert.deepEqual(await restore(api, undo, keys, plan.revision), success(keys));
    checkParams(original);
    assert.deepEqual(await previous(api), { values: selected });

    const scan = await preview(api, qr.payload);
    const one = ['ShowCustomBrightness'];
    assert.deepEqual(await restore(api, qr.payload, one, scan.revision), success(one));
    checkParams({ ...original, ShowCustomBrightness: '42' });
    assert.deepEqual(await previous(api), { values: { ShowCustomBrightness: '37' } });
  });
  console.log('Selected JSON and QR restore, stale preview and previous values across restart passed');
}
