import assert from 'node:assert/strict';
import { readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const path = 'settings/profiles';
const key = 'ShowCustomBrightness';
const writers = ['manage_setting_profile', 'apply_setting_profile'];

export function profileFixture(work) {
  const params = join(work, 'data/params/d');
  // Profile revisions require a vehicle identity, even in the disposable boot root.
  writeFileSync(join(params, 'CarName'), 'KIA EXAMPLE', { flag: 'wx' });
  const brightness = () => readFileSync(join(params, key), 'utf8');
  let id;

  async function edited(api) {
    const detail = await api(path + '/' + id);
    assert.equal(detail.name, 'Day');
    assert.equal(detail.values[key], 42);
    assert.equal(detail.current[key], 37);
    assert.equal(brightness(), '37');
    return { id, keys: [key], expected_revision: detail.revision };
  }

  async function check(api, features) {
    for (const feature of ['setting_profiles', ...writers]) assert.ok(features.has(feature), feature);
    const initial = await api(path);
    assert.equal(initial.can_manage, true);
    const created = await api(path, 'POST', { action: 'create', name: 'Day', expected_revision: initial.revision });
    id = created.profiles.find(profile => profile.name === 'Day').id;
    const saved = await api(path + '/' + id);
    assert.equal(saved.values[key], 37);
    await api(path, 'POST', { action: 'edit', id, values: { [key]: 42 }, expected_revision: saved.revision });
    const selection = await edited(api);
    const result = await api(path + '/apply', 'POST', selection);
    const snapshot = await api('settings/snapshot');
    try {
      assert.deepEqual(result, { applied: [key], failed: [], incomplete: false });
      assert.equal(snapshot.values[key], 42);
      assert.equal(brightness(), '42');
    } finally {
      await api('settings/value', 'PATCH', { name: key, value: 37, expected_version: snapshot.versions[key] });
    }
    assert.equal(brightness(), '37');
  }

  async function checkRestart(api) {
    assert.equal((await api(path)).can_manage, true);
    await edited(api);
  }

  async function checkRecovery(api) {
    const { supported_features } = await api('capabilities');
    for (const feature of writers) assert.ok(!supported_features.includes(feature), feature);
    const index = await api(path);
    assert.equal(index.can_manage, false);
    const selection = await edited(api);
    await api(path, 'POST', { action: 'delete', id, expected_revision: index.revision }, 503);
    await api(path + '/apply', 'POST', selection, 503);
    assert.deepEqual(await api(path), index);
    assert.equal(brightness(), '37');
  }

  return { check, checkRestart, checkRecovery };
}
