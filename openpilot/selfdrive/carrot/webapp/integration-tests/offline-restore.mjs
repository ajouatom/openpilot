import assert from 'node:assert/strict';
import { readFileSync, renameSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const path = 'system/backup';
const writes = ['previous_backup', 'restore_backup'];
const brightness = 'ShowCustomBrightness';
const payload = JSON.stringify({ [brightness]: '42', ShowModelView: '2', IsMetric: '0', DriverMonitoringEnabled: '0' });
const preview = (api, input) => api(path + '/preview', 'POST', { payload: input });
const request = (input, plan) => ({ payload: input, keys: [brightness], expected_revision: plan.revision });
const success = { applied: [brightness], failed: [], incomplete: false };

export function restoreFixture(work) {
  const params = join(work, 'data/params');
  const param = key => join(params, 'd', key);
  const saved = join(work, 'data/carrot/state/params_before_restore.json');
  writeFileSync(param('ShowModelView'), '0', { flag: 'wx' });
  writeFileSync(param('IsMetric'), '1', { flag: 'wx' });

  function checkParams(value) {
    assert.equal(readFileSync(param(brightness), 'utf8'), value);
    assert.equal(readFileSync(param('ShowModelView'), 'utf8'), '0');
    assert.equal(readFileSync(param('IsMetric'), 'utf8'), '1');
  }

  async function check(api, features) {
    for (const name of ['download_backup', 'preview_backup', ...writes]) assert.ok(features.has(name), name);
    const profiles = await api('settings/profiles');
    const exported = await api(path);
    assert.equal(exported[brightness], '37');
    assert.equal(exported.IsMetric, '1');
    assert.ok(!Object.hasOwn(exported, 'DriverMonitoringEnabled'));
    const plan = await preview(api, payload);
    assert.match(plan.revision, /.+/);
    assert.deepEqual(plan.changes.map(row => [row.key, row.current, row.value]), [
      [brightness, '37', '42'], ['ShowModelView', '0', '2'],
    ]);
    assert.deepEqual(plan.skipped, ['DriverMonitoringEnabled', 'IsMetric']);
    const patch = request(payload, plan);
    await api(path + '/restore', 'POST', { ...patch, keys: [brightness, 'IsMetric'] }, 400);

    // Simulate a native Params put that keeps the same visible value.
    const replacement = join(params, 'replacement');
    writeFileSync(replacement, '37');
    renameSync(replacement, param(brightness));
    assert.equal((await api(path + '/restore', 'POST', patch, 409)).code, 'CONFLICT');
    checkParams('37');
    assert.deepEqual(await api(path + '/previous'), { values: {} });

    const fresh = await preview(api, payload);
    assert.notEqual(fresh.revision, plan.revision);
    assert.deepEqual(await api(path + '/restore', 'POST', request(payload, fresh)), success);
    checkParams('42');
    const { values } = await api(path + '/previous');
    assert.deepEqual(values, { [brightness]: '37' });
    const undo = JSON.stringify(values);
    assert.deepEqual(await api(path + '/restore', 'POST', request(undo, await preview(api, undo))), success);
    checkParams('37');
    assert.deepEqual(await api('settings/profiles'), profiles);
  }

  let pending;
  async function checkRestart(api) {
    assert.deepEqual(await api(path + '/previous'), { values: { [brightness]: '42' } });
    pending = request(payload, await preview(api, payload));
    assert.match(pending.expected_revision, /.+/);
  }

  async function checkRecovery(api) {
    const { supported_features } = await api('capabilities');
    for (const name of writes) assert.ok(!supported_features.includes(name), name);
    const copy = readFileSync(saved);
    assert.equal((await api(path))[brightness], '37');
    assert.equal((await preview(api, payload)).revision, undefined);
    await api(path + '/previous', 'GET', undefined, 503);
    await api(path + '/restore', 'POST', pending, 503);
    assert.deepEqual(readFileSync(saved), copy);
    checkParams('37');
  }

  return { check, checkRestart, checkRecovery };
}
