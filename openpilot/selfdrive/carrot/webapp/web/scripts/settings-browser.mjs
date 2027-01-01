import assert from 'node:assert/strict';
import { historyLabels, sourceLabel } from '../apps/web/src/device/settings/historyLabels.ts';
import { popularCopy } from '../apps/web/src/device/settings/popularLabels.ts';

const speed = 'AutoNaviSpeedBumpSpeed';
const gap = 'TFollowGap1';

export function settingsTrial(brightness) {
  const values = {
    UseWideCamera: 0, CruiseGapLevels: 2, LeadAccelResponse: 0, SoundLanguageSetting: 'auto', DriverMonitoringMode: 0, [speed]: 80, [gap]: 110,
    AutoTurnControl: 1, AutoTurnControlRightLaneChange: 150, LatSmoothSec: 3, VehicleNaviRouteDrive: 0,
  };
  const units = { [speed]: 0 };
  let revision = 0;
  const nextVersion = () => (++revision).toString(16).padStart(16, '0');
  const versions = Object.fromEntries([brightness.name, ...Object.keys(values)].map(name => [name, nextVersion()]));
  const writes = [];
  const imports = [];
  // Newest first, like the device. One word comes from a version this client does not know.
  const changes = Array.from({ length: 70 }, (_, i) => ({
    name: i % 2 ? 'SpeedTFFactor' : 'UseWideCamera', prev: 0, next: 1, ts: 1700000000 - i,
    source: ['device', 'restore', 'intro', 'later_version'][i % 4],
  }));
  const check = { checked: 70, broken_at: null, reason: null };
  return {
    changes, check, restarts: [{ ts: 1700000000, check: { checked: 3, broken_at: 4, reason: 'altered' } }],
    history(route) {
      const params = new URL(route.request().url()).searchParams;
      const name = params.get('name');
      const rows = changes.filter(row => !name || row.name === name);
      return route.fulfill({ json: {
        changes: rows, total: rows.length, sources: [...new Set(changes.map(row => row.source))], check: this.check,
        restarts: this.restarts, recorded: true,
      } });
    },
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
        const { name, index } = data;
        assert.ok(name === gap || (name === speed && index === 1));
        assert.deepEqual(data, { name, index, expected_index: units[name] ?? 0 });
        units[name] = index;
        return route.fulfill({ json: { name, index } });
      }
      const { name, value, source } = data;
      assert.ok(Object.hasOwn(versions, name));
      // Only a test that expects an outdated version may send one.
      if (this.outdated && data.expected_version !== versions[name]) return route.fulfill({ status: 409 });
      assert.deepEqual(data, { name, value, expected_version: versions[name], ...(source && { source }) });
      versions[name] = nextVersion();
      writes.push([name, value]);
      changes.unshift({ name, value, prev: name === brightness.name ? brightness.value : values[name], next: value,
        source: source ?? 'web_ui', ts: 1700000100 + writes.length });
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

const rowOf = (page, name) => page.locator('main [data-setting="' + name + '"]');
const windowOf = page => page.locator('dialog[open]');

/** Undo and the default are ordinary saves that name their own source. */
export async function checkSettingHistory(page, base, trial, brightness, labels, checkAccessibility) {
  const locale = await page.locator('html').getAttribute('lang');
  const t = historyLabels[locale];
  const row = rowOf(page, brightness.name);
  const dialog = windowOf(page);
  const before = brightness.value;
  await row.locator('.setting-row__main').click();
  await dialog.getByRole('tab', { name: popularCopy[locale].history }).click();
  const entries = dialog.locator('.setting-history-row');
  await entries.first().waitFor();
  const undo = dialog.locator('.setting-history-row button');
  if (before !== trial.changes.find(entry => entry.name === brightness.name).next) {
    // The last answer was lost to a device change, so there is nothing safe to undo.
    assert.equal(await undo.count(), 0);
  } else {
    assert.equal(await undo.count(), 1, 'only the newest change can be undone');
    const { prev } = trial.changes[0];
    await Promise.all([page.waitForResponse(base + '/api/v1/settings/value'), undo.click()]);
    await dialog.locator('dd').first().filter({ hasText: prev + '%' }).waitFor();
    assert.deepEqual(trial.writes.at(-1), [brightness.name, prev]);
    assert.equal(trial.changes[0].source, 'undo');
    await entries.first().locator('.cw-badge').filter({ hasText: sourceLabel('undo', locale) }).waitFor();
  }
  await checkAccessibility();
  const reset = dialog.locator('.cw-dialog__foot').getByRole('button', { name: labels.reset });
  await Promise.all([page.waitForResponse(base + '/api/v1/settings/value'), reset.click()]);
  await dialog.locator('dd').first().filter({ hasText: '100%' }).waitFor();
  assert.equal(trial.changes[0].source, 'reset_defaults');
  assert.deepEqual(trial.writes.at(-1), [brightness.name, 100]);
  await reset.and(page.locator(':disabled')).waitFor();
  await dialog.locator('.cw-dialog__foot').getByRole('button', { name: labels.close, exact: true }).click();
  await dialog.waitFor({ state: 'hidden' });
  await row.locator('.setting-row__main:focus').waitFor();
  assert.equal(await row.locator('.cw-number-field__readout').innerText(), '100');
  brightness.value = 37;
  await page.reload();
}

export async function checkRecentChanges(page, trial, checkAccessibility) {
  const locale = await page.locator('html').getAttribute('lang');
  const t = historyLabels[locale];
  const dialog = windowOf(page);
  const rows = dialog.locator('.settings-audit__history .settings-audit__entry');
  await rows.first().waitFor();
  assert.equal(await rows.count(), 60);
  assert.ok(!(await dialog.innerText()).includes('later_version'));
  await dialog.getByText(t.altered).waitFor();
  await dialog.getByRole('button', { name: t.more }).click();
  assert.equal(await rows.count(), trial.changes.length);
  await dialog.getByText(t.verified.replace('{count}', '70')).waitFor();
  trial.check = { checked: 11, broken_at: 12, reason: 'unlinked' };
  await dialog.getByRole('button', { name: t.verify }).click();
  await dialog.getByText(t.broken.replace('{count}', '12')).waitFor();
  await dialog.getByText(t.unlinked).waitFor();
  await checkAccessibility();
  assert.equal(await dialog.evaluate(el => el.scrollWidth > el.clientWidth), false);
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: process.env.CARROT_SCREENSHOTS + '/settings-history-' + page.viewportSize().width + '.png', animations: 'disabled',
  });
  await dialog.getByRole('combobox', { name: t.source }).click();
  await page.getByRole('option', { name: sourceLabel('undo', locale), exact: true }).click();
  assert.equal(await rows.count(), trial.changes.filter(row => row.source === 'undo').length);
  await dialog.getByRole('combobox', { name: t.source }).click();
  await page.getByRole('option', { name: t.allSources, exact: true }).click();
  const search = dialog.getByRole('searchbox', { name: t.search });
  await search.fill('speedtf');
  assert.equal(await rows.count(), 35);
  await search.fill('no such setting');
  await dialog.getByText(t.noResults).waitFor();
  await search.fill('');
}

export async function checkSettingEditors(page, base, trial, labels, checkAccessibility) {
  let row;
  const open = async (group, name) => {
    await page.goto(base + '/settings/' + group);
    row = rowOf(page, name);
    await row.waitFor();
  };
  // One tap changes the device. There is no second step to save.
  const change = async (name, value, display, tap, problem) => {
    assert.notEqual(trial.values[name], value);
    const before = trial.writes.length;
    await Promise.all([page.waitForResponse(base + '/api/v1/settings/value'), tap()]);
    assert.deepEqual(trial.writes.slice(before), [[name, value]]);
    if (problem) await row.getByRole('alert').filter({ hasText: problem }).waitFor();
    else assert.equal(await row.getByRole('alert').count(), 0);
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    await row.locator('.setting-row__main').click();
    const fact = windowOf(page).locator('dd').first();
    await fact.filter({ hasText: display }).waitFor();
    assert.equal(await fact.innerText(), display);
    await page.goBack();
    await windowOf(page).waitFor({ state: 'hidden' });
  };

  await open('SYSTEM?group=SYS_CAMERA', 'UseWideCamera');
  await change('UseWideCamera', 1, labels.on, () => row.getByRole('switch', { checked: false }).click(), labels.historyFailed);
  await checkAccessibility();

  await open('DRIVING?group=CRUISE', 'CruiseGapLevels');
  const choice = row.locator('.cw-segmented__item').nth(1);
  const level = await choice.innerText();
  await change('CruiseGapLevels', 3, level, () => choice.click());

  await open('DRIVING?group=CRUISE', 'LeadAccelResponse');
  await row.getByRole('combobox').click();
  const response = page.getByRole('option').nth(2);
  await change('LeadAccelResponse', 2, await response.innerText(), () => response.click());

  await open('SYSTEM?group=SYS_SOUND', 'SoundLanguageSetting');
  const chinese = '中文';
  await row.getByRole('combobox').click();
  await change('SoundLanguageSetting', 'zh-CHS', chinese, () => page.getByRole('option', { name: chinese, exact: true }).click());

  const before = trial.writes.length;
  if (page.viewportSize().width === 320) {
    await open('VEHICLE?group=VEH_DM', 'DriverMonitoringMode');
    const control = row.locator('.cw-segmented__item').nth(1);
    if (await control.count()) await control.click();
    else {
      await row.getByRole('combobox').click();
      await page.getByRole('option').nth(1).click();
    }
    const dialog = page.getByRole('dialog');
    await dialog.getByRole('button', { name: labels.cancel, exact: true }).click();
    await dialog.waitFor({ state: 'hidden' });
    assert.equal(trial.writes.length, before, 'cancel must not save experimental monitoring');
  }

  // The step preference has its own receipt. It must survive a fresh snapshot
  // without writing the setting or changing the version used by Save.
  await open('DRIVING?group=SPEED', speed);
  const multiplier = row.locator('.cw-number-field__mult');
  const version = trial.versions[speed];
  assert.equal(await multiplier.innerText(), 'x1');
  await Promise.all([page.waitForResponse(base + '/api/v1/settings/unit'), multiplier.click()]);
  await multiplier.filter({ hasText: 'x2' }).waitFor();
  await page.reload();
  assert.equal(await multiplier.innerText(), 'x2');
  assert.equal(await row.locator('.cw-number-field__readout').innerText(), '49.71');
  assert.equal(trial.versions[speed], version);
  assert.equal(trial.writes.length, before, 'changing the multiplier must not write a value');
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
  await change(speed, 83, '51.57 mph', () => row.locator('.cw-number-field__btn').last().click());

  // The catalog moves this one in fives, but x1 is one and x100 a hundred, as printed on the button.
  await open('DRIVING?group=CRUISE', gap);
  const factor = row.locator('.cw-number-field__mult');
  const value = 110;
  for (const size of [1, 2, 5, 10, 50, 100]) {
    if (size > 1) await Promise.all([page.waitForResponse(base + '/api/v1/settings/unit'), factor.click()]);
    await factor.filter({ hasText: new RegExp('^x' + size + '$') }).waitFor();
    for (const [button, next] of [['last', value + size], ['first', value]]) {
      const count = trial.writes.length;
      await Promise.all([page.waitForResponse(base + '/api/v1/settings/value'), row.locator('.cw-number-field__btn')[button]().click()]);
      assert.deepEqual(trial.writes.slice(count), [[gap, next]]);
      assert.equal(await row.locator('.cw-number-field__readout').innerText(), String(next));
    }
  }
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
  // Research consent belongs to one device and is not copied with the other values.
  const names = snapshot.categories.flatMap(c => c.groups.flatMap(g => g.sections.flatMap(s => s.items)))
    .filter(name => name !== 'CarrotResearchMode');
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
  // Refresh reads the page and the export again.
  const changed = route => route.fulfill({ json: snapshot });
  await page.route(path, changed);
  await Promise.all([page.waitForResponse(path), refresh.click()]);
  await page.waitForFunction(text => document.querySelector('dialog textarea')?.value === text, expected());
  await page.unroute(path, changed);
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
    const broken = route => route.fulfill({ json: {} });
    await page.route(path, broken);
    await refresh.click();
    await dialog.getByText(labels.jsonFailed).waitFor();
    await dialog.getByText(labels.auditFailed).waitFor();
    assert.ok(await page.locator('main .cw-page-head__control').count(), 'a failed refresh keeps the page');
    await page.unroute(path, broken);
    assert.equal(await copy.count(), 0, 'failed refresh must discard the stale export');
  }
}
