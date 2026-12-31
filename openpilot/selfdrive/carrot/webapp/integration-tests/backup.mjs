import assert from 'node:assert/strict';

// Legacy server/services/params.py fixtures with this branch's Params names.
// IsMetric and ShowCustomBrightness use short codes in CQR2–4, LegacySetting uses a fallback name.
const values = { ShowCustomBrightness: '42', IsMetric: '1', LegacySetting: '7' };
const legacy = [
  'CQR1.eNoNi8EKgzAQBf_lnXuxCIUc9VSwJz-grGGJoTUJ2U2LiP_u3mYG5oDuheFQqNIm74X8pxXc8OMqMSe4zpi-' +
    'jQXuwLzm_9hE8zbUGFZNLNbR3-14you1Rm_emU4cyO8zq8YUrD1wnhc16CTd.18c80412ad79100c',
  'CQR2.eNqLNtKJjlbSdawMUdJRMlSK1YlWijdxLwVyTIyUYmN1qpV8UtMTkyuDU0tKMvPSlayUzJVqYwGIMg9E.305a55287c04',
  'CQR3:-H1B8GFD0-LUPHC5GV2H0.DG+RATU1* C1EC9FF7$CBWE3/DHH030:335A3FCEB6D4',
  'CQR4:NCFGPCQPH/DLK+OBSGFNTUL4D11E7MXKD2KC3$CTJDPC92-B$K6O303UPB0:C8EBA5C84663',
];

export async function verifyBackup(api, url) {
  const path = 'system/backup';
  const preview = (payload, status) => api(path + '/preview', 'POST', { payload }, status);
  const download = await fetch(url + '/download/params_backup.json', {
    redirect: 'error', signal: AbortSignal.timeout(15000),
  });
  assert.equal(download.status, 200);
  assert.equal(download.headers.get('content-disposition'), 'attachment; filename=params_backup.json');
  assert.match(download.headers.get('content-type'), /^application\/json\b/);
  const file = await download.text();
  const exported = await api(path);
  assert.deepEqual(JSON.parse(file), exported);
  assert.equal(exported.ShowCustomBrightness, '37');
  assert.equal(exported.IsMetric, '1');
  assert.equal(exported.CarSelected3, 'MOCK');
  assert.equal(exported.SoundVolumeAdjust, '100'); // No file, use the Params default.
  const excluded = ['DriverMonitoringSessionDisabled', 'JetsonLegacyUpdatePending',
    'RouteCount', 'LastUpdateRouteCount', 'UptimeOnroad', 'UptimeOffroad', 'LastUpdateUptimeOnroad',
    'DriverMonitoringEnabled', 'ModelVSignalDecel', 'GitBranch', 'CarParams', 'LiveParameters'];
  for (const key of excluded) assert.ok(!Object.hasOwn(exported, key), key);

  const qr = await api(path + '/qr');
  assert.match(qr.payload, /^CQR4:/);
  assert.equal(qr.count, Object.keys(exported).length);
  const unchanged = { changes: [], same: qr.count, skipped: [] };
  assert.deepEqual(await preview(file), unchanged);
  assert.deepEqual(await preview(qr.payload), unchanged);

  // A read-only preview can still compare native keys and defaults without a restore revision.
  const native = await preview(JSON.stringify({ IsMetric: '0', SoundVolumeAdjust: '75' }));
  assert.equal(native.revision, undefined);
  assert.deepEqual(native.changes.map(row => [row.key, row.current, row.value]), [
    ['IsMetric', '1', '0'], ['SoundVolumeAdjust', '100', '75'],
  ]);

  const expected = {
    changes: [{ key: 'ShowCustomBrightness', current: '37', value: '42' }],
    same: 1, skipped: ['LegacySetting'],
  };
  for (const payload of [JSON.stringify(values), ...legacy]) {
    const result = await preview(payload);
    assert.ok(result.changes[0].label.title.ko);
    delete result.changes[0].label;
    assert.deepEqual(result, expected, payload.slice(0, 4));
  }
  const mixed = { ...values, SoundVolumeAdjust: 'invalid', ...Object.fromEntries(excluded.map(key => [key, '1'])) };
  const result = await preview(JSON.stringify(mixed));
  delete result.changes[0].label;
  assert.deepEqual(result.changes, expected.changes);
  assert.equal(result.same, expected.same);
  assert.deepEqual(result.skipped.sort(), [...excluded, 'LegacySetting', 'SoundVolumeAdjust'].sort());

  const damaged = qr.payload.slice(0, -1) + (qr.payload.endsWith('0') ? '1' : '0');
  const mib = 1024 * 1024;
  for (const payload of ['{', '{}', '{"":42}', damaged, file.padEnd(mib + 1)]) {
    assert.equal((await preview(payload, 400)).code, 'INVALID_REQUEST');
  }
  assert.equal((await preview(file.padEnd(2 * mib), 413)).code, 'INVALID_REQUEST');
}
