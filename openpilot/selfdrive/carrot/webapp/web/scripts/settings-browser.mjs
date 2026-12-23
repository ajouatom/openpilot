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
  const imports = [];
  return {
    features: ['update_setting', 'update_setting_unit', 'import_setting_units'], values, units, versions, writes, imports,
    respond(route, path) {
      const request = route.request();
      if (path === '/api/v1/settings/unit/import') {
        assert.equal(request.method(), 'POST');
        const { units: incoming } = request.postDataJSON();
        imports.push(incoming);
        if (this.resetImport) return route.fulfill({ json: { units: { AutoTurnControlRightLaneChange: 0 } } });
        for (const [name, index] of Object.entries(incoming)) units[name] ||= index;
        return this.loseImport ? route.abort() : route.fulfill({ json: { units: incoming } });
      }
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
  const key = 'carrot.settingUnitIndex.v1';
  const previous = { [speed]: 3, AutoTurnControlRightLaneChange: '2', OtherCar: 3 };
  const stored = () => page.evaluate(k => JSON.parse(localStorage.getItem(k)), key);
  trial.loseImport = page.viewportSize().width === 320;
  trial.resetImport = page.viewportSize().width === 844;
  await page.evaluate(([k, v]) => localStorage.setItem(k, JSON.stringify(v)), [key, previous]);
  await page.reload();
  await multiplier.filter({ hasText: 'x2' }).waitFor();
  if (trial.loseImport) {
    assert.deepEqual(await stored(), previous, 'lost receipt preserves the original copy');
    await page.reload();
    await multiplier.filter({ hasText: 'x2' }).waitFor();
  }
  assert.deepEqual(trial.imports, [{ AutoTurnControlRightLaneChange: 2 }]);
  assert.deepEqual(await stored(), { OtherCar: 3 });
  assert.equal(trial.writes.length, before);
  await page.locator('main .cw-number-field__btn').last().click();
  await submit(speed, 83, '51.57 mph');
}

export async function checkSettingsJson(page, base, labels, checkAccessibility) {
  const dialog = page.getByRole('dialog');
  const summary = dialog.locator('summary').filter({ hasText: labels.json });
  const field = dialog.getByRole('textbox', { name: labels.json });
  const copy = dialog.getByRole('button', { name: labels.copyJson });
  const refresh = dialog.getByRole('button', { name: labels.refresh });
  const path = base + '/api/v1/settings/snapshot';
  const [response] = await Promise.all([page.waitForResponse(path), summary.press('Enter')]);
  const snapshot = await response.json();
  const names = snapshot.categories.flatMap(c => c.groups.flatMap(g => g.sections.flatMap(s => s.items)));
  const expected = () => JSON.stringify(Object.fromEntries(names.map(k => [k, snapshot.values[k] ?? ''])), null, 2);
  assert.equal(await field.inputValue(), expected());
  assert.equal(await field.isEditable(), false);
  assert.equal(snapshot.values.UseWideCamera, 0);
  assert.ok(names.includes('NNFF') && names.includes('AutoTurnControlRightLaneChange'));
  assert.equal(await dialog.evaluate(el => el.scrollWidth > el.clientWidth), false);
  await checkAccessibility();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: process.env.CARROT_SCREENSHOTS + '/settings-json-' + page.viewportSize().width + '.png', animations: 'disabled',
  });

  // Refresh with a changed device value, an unavailable value and a non-catalog key.
  Object.assign(snapshot.values, { [speed]: 83, SoundLanguageSetting: 'zh-CHS', OutsideCatalog: 42 });
  delete snapshot.values.NNFF;
  await page.route(path, route => route.fulfill({ json: snapshot }), { times: 1 });
  await Promise.all([page.waitForResponse(path), refresh.click()]);
  await page.waitForFunction(text => document.querySelector('dialog textarea')?.value === text, expected());
  const missing = names.filter(name => !Object.hasOwn(snapshot.values, name)).length;
  await dialog.getByText(labels.jsonMissing.replace('{count}', String(missing))).waitFor();

  // Exercise plain HTTP without writing to the host clipboard.
  await page.evaluate(() => {
    Object.defineProperty(navigator, 'clipboard', { configurable: true, value: undefined });
    document.execCommand = command => {
      const input = document.activeElement;
      if (command !== 'copy' || !(input instanceof HTMLTextAreaElement)) return false;
      window.settingsCopied = input.value.slice(input.selectionStart, input.selectionEnd);
      return true;
    };
  });
  const noticePath = base + '/api/v1/jobs/notice';
  const notices = [];
  await page.route(noticePath, route => {
    assert.equal(route.request().method(), 'POST');
    notices.push(route.request().postDataJSON());
    // A lost response cannot cause another write or undo the clipboard action.
    return route.fulfill({ status: 503 });
  });
  await Promise.all([page.waitForResponse(noticePath), copy.click()]);
  await dialog.getByText(labels.jsonCopied.replace('{count}', String(names.length))).waitFor();
  assert.equal(await page.evaluate(() => window.settingsCopied), expected());
  await page.evaluate(() => { document.execCommand = () => false; });
  await copy.click();
  await dialog.getByText(labels.jsonManual).waitFor();
  assert.ok(await field.evaluate(el => el === document.activeElement && el.selectionStart === 0 && el.selectionEnd === el.value.length));
  await page.unroute(noticePath);
  assert.deepEqual(notices, [{ action: 'settings_copied', count: names.length }]);
  await page.evaluate(() => { delete document.execCommand; delete navigator.clipboard; delete window.settingsCopied; });

  if (page.viewportSize().width === 320) {
    await page.route(path, route => route.fulfill({ json: {} }), { times: 1 });
    await refresh.click();
    await dialog.getByText(labels.jsonFailed).waitFor();
    assert.equal(await copy.count(), 0, 'failed refresh must discard the stale export');
  }
}
