import assert from 'node:assert/strict';
import { LOCALES } from '../apps/web/src/shared/lib/shell-copy/index.ts';

const speed = 'AutoTurnControlSpeedTurn';

export function settingsTrial(brightness) {
  const values = {
    UseWideCamera: 0, CruiseGapLevels: 2, SpeedTFFactor: 10, SoundLanguageSetting: 'auto', DriverMonitoringMode: 0, [speed]: 80,
    AutoTurnControl: 1, AutoTurnControlRightLaneChange: 150, AutoTurnControlTurnEnd: 3, AutoTurnMapChange: 0,
  };
  const units = { [speed]: 0 };
  let revision = 0;
  const nextVersion = () => (++revision).toString(16).padStart(16, '0');
  const versions = Object.fromEntries([brightness.name, ...Object.keys(values)].map(name => [name, nextVersion()]));
  const writes = [];
  return {
    features: ['update_setting', 'update_setting_unit'], values, units, versions, writes,
    respond(route, path) {
      const request = route.request();
      assert.equal(request.method(), 'PATCH');
      const data = request.postDataJSON();
      if (path === '/api/v1/settings/unit') {
        assert.deepEqual(data, { name: speed, index: 1, expected_index: units[speed] });
        units[speed] = data.index;
        return route.fulfill({ json: { name: speed, index: units[speed] } });
      }
      const { name, value } = data;
      assert.ok(Object.hasOwn(versions, name));
      assert.deepEqual(data, { name, value, expected_version: versions[name] });
      versions[name] = nextVersion();
      writes.push([name, value]);
      if (name === brightness.name) {
        brightness.writes++;
        if (brightness.response === 'conflict') {
          brightness.value = 50;
          return route.fulfill({ status: 409 });
        }
        brightness.value = value;
        if (brightness.response === 'lost') return route.abort();
      } else {
        values[name] = value;
      }
      return route.fulfill({ json: { name, value, version: versions[name], history_failed: name === 'UseWideCamera' } });
    },
  };
}

export async function checkSettingEditors(page, base, trial, labels, checkAccessibility) {
  const open = (group, name) => page.goto(base + '/settings/' + group + '&item=' + name);
  const save = page.locator('main [role=group] > .cw-btn--primary');
  const current = page.locator('main dd').first();
  const select = page.getByRole('combobox', { name: labels.draft });
  const submit = async (name, value, display, status = labels.saved) => {
    assert.notEqual(trial.values[name], value, 'a draft must not change the device');
    await save.click();
    await page.locator('main .app-prefs-group [role=status]').filter({ hasText: status }).waitFor();
    assert.deepEqual(trial.writes.at(-1), [name, value]);
    assert.equal(await current.innerText(), display);
    assert.ok(await save.isDisabled());
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
  };

  await open('SYSTEM?group=SYS_CAMERA', 'UseWideCamera');
  await page.getByRole('switch', { name: labels.draft, checked: false }).click();
  assert.equal(await current.innerText(), labels.off);
  await submit('UseWideCamera', 1, labels.on, labels.historyFailed);
  await checkAccessibility();

  await open('DRIVING?group=CRUISE', 'CruiseGapLevels');
  const choice = page.locator('main .cw-segmented__item').nth(1);
  const level = await choice.innerText();
  await choice.click();
  await submit('CruiseGapLevels', 3, level);

  await open('DRIVING?group=CRUISE', 'SpeedTFFactor');
  await select.click();
  await page.getByRole('option', { name: '1.2×', exact: true }).click();
  await submit('SpeedTFFactor', 12, '1.2×');

  await open('SYSTEM?group=SYS_SOUND', 'SoundLanguageSetting');
  const chinese = LOCALES.find(language => language.id === 'zh-Hans').name;
  await select.click();
  await page.getByRole('option', { name: chinese, exact: true }).click();
  await submit('SoundLanguageSetting', 'zh-CHS', chinese);

  const before = trial.writes.length;
  if (page.viewportSize().width === 320) {
    await open('VEHICLE?group=VEH_DM', 'DriverMonitoringMode');
    await select.click();
    await page.getByRole('option').nth(1).click();
    await save.click();
    const dialog = page.getByRole('dialog');
    await dialog.getByRole('button', { name: labels.cancel, exact: true }).click();
    await dialog.waitFor({ state: 'hidden' });
    assert.equal(trial.writes.length, before, 'cancel must not save experimental monitoring');
  }

  // The step preference has its own receipt. It must survive a fresh snapshot
  // without writing the setting or changing the version used by Save.
  await open('ATC?group=ATC_GENERAL', speed);
  const multiplier = page.locator('main .cw-number-field__mult');
  const version = trial.versions[speed];
  assert.equal(await multiplier.innerText(), 'x1');
  await Promise.all([page.waitForResponse(base + '/api/v1/settings/unit'), multiplier.click()]);
  await multiplier.filter({ hasText: 'x2' }).waitFor();
  await page.reload();
  assert.equal(await multiplier.innerText(), 'x2');
  assert.equal(await current.innerText(), '49.71 mph');
  assert.equal(trial.versions[speed], version);
  assert.equal(trial.writes.length, before, 'changing the multiplier must not write a value');
  assert.ok(await save.isDisabled());
  await checkAccessibility();
  await page.locator('main .cw-number-field__btn').last().click();
  await submit(speed, 83, '51.57 mph');
}
