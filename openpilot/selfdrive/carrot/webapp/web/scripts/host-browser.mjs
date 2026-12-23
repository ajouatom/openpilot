// Run only against the disposable loopback host. No API interception.
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { chromium } from 'playwright-core';
import { labels as stockLabels } from '../apps/web/src/device/stock/labels.ts';
import { copy } from '../apps/web/src/device/settings/labels.ts';
import { profileLabels } from '../apps/web/src/device/settings/profileLabels.ts';
import { labels as updateLabels } from '../apps/web/src/device/update/labels.ts';
import { policyLabels } from '../apps/web/src/device/update/policy-labels.ts';
import { visionConfigFixture, visionStatusFixture } from '../packages/protocol/test/vision-fixture.mjs';
import { exercisePreferences } from './preferences-browser.mjs';
import { checkInlineSettings } from './host-settings-browser.mjs';
import { labels as models } from '../apps/web/src/device/models/labels.ts';
import { labels as backupLabels } from '../apps/web/src/device/backup/labels.ts';

const [baseURL, phase = 'check'] = process.argv.slice(2);
assert.match(baseURL, /^http:\/\/127\.0\.0\.1:\d+$/);
const name = 'ShowCustomBrightness';
const labels = copy.ko;
const button = (root, name) => root.getByRole('button', { name, exact: true });
const browser = await chromium.launch({ channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME });
try {
  const context = await browser.newContext({ baseURL, locale: 'ko-KR', viewport: { width: 390, height: 844 } });
  context.setDefaultTimeout(8000);
  const errors = [];
  context.on('page', page => page.on('pageerror', error => errors.push(error.message)));
  const first = await context.newPage();

  async function api(path, method = 'GET', data) {
    const result = await context.request.fetch('/api/v1/' + path, {
      method, data, headers: { Origin: baseURL }, maxRedirects: 0,
    });
    assert.equal(result.status(), 200, method + ' ' + path);
    return result.json();
  }

  if (phase === 'maps') {
    const { verifyMaps } = await import('./mapbox-browser.mjs');
    await verifyMaps(first, api);
  } else if (phase === 'settings') {
    await guide(first);
    await vision(first);
    await backup(first, api);
    await chooseModel(first, api);
    await settings(first, await context.newPage(), api);
  } else if (phase === 'check') {
    await preferences(first, await context.newPage(), api);
    await checkUpdate(first, api);
  } else {
    assert.ok(phase === 'switch' || phase === 'restart');
    await verifyBranch(first, api);
  }
  assert.deepEqual(errors, []);
  console.log('Host browser passed: ' + phase);
} finally {
  await browser.close();
}

async function backup(page, api) {
  await page.goto('/system/backup');
  const field = name => page.locator('[data-backup="' + name + '"]');
  const download = async link => {
    const [file] = await Promise.all([page.waitForEvent('download'), link.click()]);
    return { name: file.suggestedFilename(), buffer: await readFile(await file.path()) };
  };
  const json = await download(field('file'));
  assert.equal(json.name, 'params_backup.json');
  const values = JSON.parse(json.buffer);
  assert.equal(values[name], '37');
  await field('qr').locator('button').click();
  const png = await download(field('png'));
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  await field('scan').setInputFiles({ ...png, mimeType: 'image/png' });
  const summary = backupLabels.ko.summary.replace('{same}', String(Object.keys(values).length))
    .replace('{changed}', '0').replace('{skipped}', '0');
  await field('summary').filter({ hasText: summary }).waitFor();
  await field('upload').setInputFiles({ ...json, mimeType: 'application/json',
    buffer: Buffer.from(JSON.stringify({ ...values, [name]: '42' })) });
  await field('change').waitFor();
  assert.equal(await field('change').locator('th').getAttribute('title'), name);
  assert.match(await field('change').locator('th').innerText(), /[가-힣]/);
  assert.deepEqual(await field('change').locator('td').allInnerTexts(), ['37', '42']);
  async function restore(value) {
    await field('change').getByRole('checkbox').press('Space');
    await field('restore').locator('button').click();
    await field('confirm').locator('button').click();
    await field('result').and(page.locator('[data-applied="1"][data-failed="0"]')).waitFor();
    assert.equal((await api('settings/snapshot')).values[name], value);
  }
  await restore(42);
  const fresh = await download(field('file'));
  assert.equal(fresh.name, json.name);
  assert.equal(JSON.parse(fresh.buffer)[name], '42');
  await field('previous').locator('button').click();
  await field('change').waitFor();
  assert.deepEqual(await field('change').locator('td').allInnerTexts(), ['42', '37']);
  await restore(37);
  console.log('Host browser passed: JSON, full QR image round trip, selective restore and undo');
}

async function chooseModel(page, api) {
  const { internal } = await api('system/models');
  const [other, newer] = internal.options.filter(item => item.id !== internal.pending);
  await page.goto('/system/models');
  const group = page.locator('[data-kind=internal]');
  await group.locator('[data-model="' + other.id + '"]').click();
  // A separate client changes this group while the confirmation is open.
  await api('system/models', 'PATCH', { kind: 'internal', id: newer.id, expected: internal.pending });
  const approve = button(page.locator('dialog[open]'), models.ko.confirm);
  await approve.click();
  await page.getByText(models.ko.conflict).waitFor();
  await group.locator('[data-boot=pending]').filter({ hasText: newer.name }).waitFor();
  await group.locator('[data-model="' + other.id + '"]').click();
  await approve.click();
  await group.locator('[data-boot=pending]').filter({ hasText: other.name }).waitFor();
  const saved = (await api('system/models')).internal;
  assert.equal(saved.current, internal.current);
  assert.equal(saved.pending, other.id);
  console.log('Host browser passed: concurrent model selection, refresh and next-boot readback');
}

async function guide(page) {
  await page.goto('/system/device');
  const [response] = await Promise.all([
    page.waitForResponse('/api/v1/device/guide/1'),
    button(page, stockLabels.ko.dvGuide).click(),
  ]);
  const original = await readFile(new URL('../../../../assets/training/step0.png', import.meta.url));
  assert.equal(response.status(), 200);
  assert.equal(response.headers()['content-length'], String(original.length));
  assert.deepEqual(await response.body(), original);
  const dialog = page.getByRole('dialog');
  const url = await dialog.getByRole('img').evaluate(async img => { await img.decode(); return img.src; });
  assert.ok(url.startsWith('blob:'));
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  assert.equal(await page.evaluate(url => fetch(url).then(() => true, () => false), url), false);
}

async function vision(page) {
  const response = async (path, method = 'GET') => {
    const url = baseURL + '/xiaoge/api/' + path;
    const result = await page.waitForResponse(r => r.url() === url && r.request().method() === method);
    assert.equal(result.status(), 200, method + ' ' + path);
    return result;
  };
  const [frame, navigation] = await Promise.all([
    response('snapshot?stream=wide'), page.goto('/xiaoge?lang=ko'),
  ]);
  assert.equal(navigation.url(), baseURL + '/xiaoge/?lang=ko');
  const jpeg = await readFile(new URL('../apps/web/src/entities/logs/media/road-1.jpg', import.meta.url));
  assert.equal(frame.headers()['content-type'], 'image/jpeg');
  assert.equal(frame.headers()['content-length'], String(jpeg.length));
  assert.deepEqual(await frame.body(), jpeg);
  const panel = page.locator('main .device-vision[data-state=ready]');
  const src = await panel.locator('.device-vision__frame img').evaluate(async img => { await img.decode(); return img.src; });
  assert.ok(src.startsWith('blob:'));

  await panel.locator('.device-vision__tune').click();
  const tuning = page.locator('dialog.vision-tuning[open]');
  await tuning.locator('.cw-number-field__btn').nth(1).click();
  const [settings] = await Promise.all([
    response('settings', 'POST'), tuning.locator('.cw-dialog__foot .cw-btn--primary').click(),
  ]);
  const threshold = (Math.round(visionStatusFixture().threshold * 100) + 1) / 100;
  assert.deepEqual(settings.request().postDataJSON(), { threshold });
  assert.equal((await settings.json()).threshold, threshold);
  await tuning.waitFor({ state: 'hidden' });

  const original = visionConfigFixture();
  const [config] = await Promise.all([response('config'), panel.locator('.device-vision__edit').click()]);
  assert.deepEqual(await config.json(), original);
  const points = page.locator('.vision-editor__scene g[data-active=true] rect');
  await points.first().waitFor();
  assert.equal(await points.count(), original.poly_left.length);
  await page.locator('.vision-editor__add').click();
  const [saved] = await Promise.all([response('config', 'POST'), page.locator('.vision-editor__save').click()]);
  const edited = await saved.json();
  assert.equal(edited.poly_left.length, original.poly_left.length + 1);
  assert.deepEqual(edited.poly_right, original.poly_right);
  await page.locator('.vision-editor__reset').click();
  const [deleted, restored] = await Promise.all([
    response('config', 'DELETE'), response('config'), page.locator('.vision-editor__confirm').click(),
  ]);
  assert.deepEqual(await deleted.json(), { success: true });
  assert.deepEqual(await restored.json(), original);
  await page.locator('.vision-editor__reset:enabled').waitFor();
  assert.equal(await points.count(), original.poly_left.length);
  await page.keyboard.press('Escape');
  await page.locator('.vision-editor').waitFor({ state: 'hidden' });
  console.log('Host browser passed: ONNX relay, JPEG, threshold and region save/restore');
}

async function settings(first, second, api) {
  await Promise.all([first, second].map(async page => {
    await page.goto('/system');
    await page.locator('nav a[href="/settings"]:visible').click();
    await page.locator('main a[href$="group=DISP_BRIGHT"]').waitFor();
    assert.equal(await page.locator('html').getAttribute('lang'), 'ko');
  }));

  // Only the read state crosses tabs. It must not mutate the device history.
  const history = await api('jobs');
  const unread = '.app-notifications__count[data-visible=true]';
  await second.locator(unread).waitFor();
  await first.locator('.app-notifications').click();
  await first.locator('.notification-center__read-all').click();
  await second.locator(unread).waitFor({ state: 'hidden' });
  await first.keyboard.press('Escape');
  await first.locator('dialog[open]').waitFor({ state: 'hidden' });
  assert.deepEqual(await api('jobs'), history);

  // Save the same starting values as a profile and as an audit baseline.
  const dialog = first.locator('dialog[open]');
  await button(first, labels.profile).click();
  await button(dialog, profileLabels.ko.add).click();
  await dialog.getByRole('textbox').fill('출발 전');
  await button(dialog, labels.save).click();
  await dialog.getByText('출발 전', { exact: true }).waitFor();
  await first.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await button(first, labels.audit).click();
  await dialog.getByText(labels.missing).waitFor();
  await button(dialog, labels.saveBaseline).click();
  await dialog.getByText(labels.same).waitFor();
  await first.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });

  await Promise.all([first, second].map(async page => {
    await page.locator('main a[href$="group=DISP_BRIGHT"]').click();
    await page.locator('main a[href$="item=' + name + '"]').click();
    await page.locator('main dd').first().filter({ hasText: '37%' }).waitFor();
  }));
  await button(first, labels.addFavorite).click();
  await button(first, labels.removeFavorite).waitFor();
  await button(first, labels.increase).click();
  await button(second, labels.decrease).click();

  async function save(page, value, status, current = 42, row) {
    const scope = row ?? page.locator('main');
    const submit = button(scope, labels.save);
    const [write, read] = await Promise.all([
      page.waitForResponse('/api/v1/settings/value'),
      page.waitForResponse('/api/v1/settings/snapshot'),
      submit.click(),
    ]);
    assert.equal(write.status(), status);
    const patch = write.request().postDataJSON();
    assert.equal(patch.name, name);
    assert.equal(patch.value, value);
    assert.equal(read.status(), 200);
    const refreshed = await read.json();
    assert.equal(refreshed.values[name], current);
    assert.deepEqual(refreshed.favorites, [name]);
    await scope.locator('[role=status]').filter({ hasText: status === 200 ? labels.saved : labels.conflict }).waitFor();
    assert.equal(await scope.locator('.cw-number-field__readout').innerText(), String(current));
    if (row) await submit.waitFor({ state: 'hidden' });
    else {
      assert.equal(await scope.locator('dd').first().innerText(), current + '%');
      assert.ok(await submit.isDisabled());
    }
    return { before: patch.expected_version, after: refreshed.versions[name] };
  }
  const winner = await save(first, 42, 200);
  assert.notEqual(winner.before, winner.after);
  assert.deepEqual(await save(second, 32, 409), winner);

  const profile = (await api('settings/profiles')).profiles.find(row => row.name === '출발 전');
  assert.ok(profile);
  const detail = await api('settings/profiles/' + profile.id);
  assert.equal(detail.values[name], 37);
  assert.equal(detail.current[name], 42);
  const audit = await api('settings/audit');
  assert.equal(audit.comparison, 'different');
  assert.deepEqual(audit.differences.map(({ name, prev, next }) => [name, prev, next]), [[name, 37, 42]]);
  assert.deepEqual(audit.history.map(({ name, source, prev, next }) => [name, source, prev, next]), [
    [name, 'web_ui', 37, 42], [name, 'restore', 42, 37], [name, 'restore', 37, 42],
  ]);
  await checkInlineSettings(first, second, api, save, name, labels);

  const metric = (await api('device/settings')).controls.find(item => item.key === 'IsMetric');
  assert.equal(metric.value, '1');
  await api('device/settings', 'PATCH', { key: metric.key, version: metric.version, value: '0', confirmed: false });
  assert.equal((await api('settings/snapshot')).is_metric, false);
  assert.equal((await api('settings/audit')).comparison, 'incompatible');
  const vehicle = await api('device/vehicle');
  const selected = 'Kia EV6 (with HDA II) 2022-24';
  await api('device/vehicle', 'PATCH', { name: selected, version: vehicle.version });
  const pending = await api('device/vehicle');
  assert.equal(pending.selected, selected);
  assert.equal(pending.fingerprint, vehicle.fingerprint);
  assert.equal(pending.restart_required, true);

  console.log('Host browser passed: two tabs, shared reads, settings recovery, profiles, favorites, audit, stock, vehicle');
}

async function preferences(first, second, api) {
  // Each page starts from the same policy. Changing one field must preserve
  // another tab's work, and a stale edit to that same field must conflict.
  const { head } = await api('system/update');
  assert.ok(head);
  await first.goto(baseURL + '/drive');
  await first.locator('.drive-divider:not([aria-disabled=true])').waitFor();
  const orientation = await first.locator('.drive-workspace').getAttribute('data-orientation');
  const group = 'carrot_navi_' + orientation;
  const swap = async () => {
    await first.locator('.drive-dock__btn--layout').click();
    const button = first.locator('dialog[open] .drive-layout__swap');
    await button.click();
    await button.and(first.locator(':enabled')).waitFor();
    await first.keyboard.press('Escape');
    await first.locator('dialog[open]').waitFor({ state: 'hidden' });
  };
  await swap();
  const saved = await api('web-settings');
  assert.deepEqual([saved[group + '_area_1'], saved[group + '_area_2']], ['navigation', 'vision']);
  await first.reload();
  await first.locator('[data-slot=area1] .drive-empty-state__name').getByText('Carrot Navi').waitFor();
  await swap();
  await exercisePreferences(first, baseURL);
  await first.getByRole('heading', { name: '어서 오세요.' }).waitFor();
  // A retry with no differences can finish setup without rewriting Params.
  const current = (await api('settings/snapshot')).values[name];
  const previous = await api('system/backup/previous');
  await first.locator('button.intro-restore').click();
  await first.locator('[data-backup=text]').fill(JSON.stringify({ [name]: String(current) }));
  await first.locator('[data-backup=preview] button').click();
  await first.locator('[data-backup=confirm] button').click();
  await first.locator('button.intro-next').click();
  await first.locator('[data-step=legal] button.intro-next').click();
  await first.locator('[data-step=review] button.intro-apply').click();
  await first.locator('[data-step=done]').waitFor();
  assert.equal((await api('intro/state')).reason, 'restored_file');
  assert.equal((await api('settings/snapshot')).values[name], current);
  assert.deepEqual(await api('system/backup/previous'), previous);
  console.log('Host browser passed: setup confirmation with unchanged backup and intact rollback copy');
  const panel = page => page.locator('.device-update__policy');
  await Promise.all([first, second].map(async page => {
    await page.goto('/system/update');
    await panel(page).locator('[data-value="off"]:enabled').waitFor();
  }));
  const target = 'system/update/policy';
  const toggle = async page => {
    const [response] = await Promise.all([
      page.waitForResponse(r => r.url().endsWith(target) && r.request().method() === 'PATCH'),
      panel(page).getByRole('switch').click(),
    ]);
    assert.equal(response.status(), 200);
  };
  const select = async (page, mode, status) => {
    await panel(page).getByRole('combobox').click();
    const [response] = await Promise.all([
      page.waitForResponse(r => r.url().endsWith(target) && r.request().method() === 'PATCH'),
      panel(page).getByRole('option', { name: policyLabels.ko[mode], exact: true }).click(),
    ]);
    assert.equal(response.status(), status);
  };
  await toggle(first);
  await select(second, 'park', 200);
  await panel(second).locator('[role=switch][aria-checked=true]:enabled').waitFor();
  await select(first, 'disengaged', 409);
  await panel(first).getByText(policyLabels.ko.conflict).waitFor();
  await panel(first).locator('[data-value="park"]:enabled').waitFor();
  await toggle(first);
  const policy = { auto_update_git_pull: false, auto_update_reboot: 'park' };
  assert.equal((await api('web-settings')).web_language, 'ko');
  assert.deepEqual(await api('web-settings/upload'), { stored: false });
  assert.deepEqual(await api('system/update/policy'), policy);
  assert.equal((await api('system/update')).head, head);
  console.log('Host browser passed: layout swap, playback preferences, upload reset and policy merge/conflict');
}

async function version(page, field, hash, name, number) {
  const row = page.locator(`dd[data-version="${field}"]`);
  await row.filter({ hasText: hash.slice(0, 9) }).waitFor();
  assert.equal(await row.getAttribute('title'), hash);
  const text = await row.innerText();
  for (const part of [name, number]) assert.ok(text.includes(part), field + ' expected ' + part + ' in ' + text);
}

async function refresh(page) {
  const [response] = await Promise.all([
    page.waitForResponse('/api/v1/system/update/check'),
    page.locator('.device-update__check').click(),
  ]);
  assert.equal(response.status(), 200);
  return response.json();
}

async function checkUpdate(page, api) {
  const report = await refresh(page);
  assert.equal(report.pending_count, 1);
  assert.equal(report.upstream, 'origin/release');
  assert.equal(report.target_version, '1.1');
  const pending = updateLabels.ko.pending(report.pending_count);
  await version(page, 'running', report.head, 'release', '1.0');
  await version(page, 'checkout', report.head, 'release', '1.0');
  await version(page, 'remote', report.target, 'origin/release', '1.1');
  const build = (await api('capabilities')).server_build_id;
  await page.locator('dd[data-version="build"]').filter({ hasText: build }).waitFor();
  await page.locator('.device-update__pending').filter({ hasText: pending }).waitFor();
  const system = page.locator('nav a[href="/system"]:visible');
  assert.equal(await system.locator('.app-nav__count').innerText(), String(report.pending_count));
  assert.equal(await system.getAttribute('aria-description'), pending);
  await page.locator('nav a[href="/settings"]:visible').click();
  await page.locator('.app-notifications').click();
  await page.locator('.notification-center__update').filter({ hasText: pending }).click();
  await page.waitForURL('/system/update');
  await page.locator('.device-update__install:enabled').waitFor();
}

async function verifyBranch(page, api) {
  await page.goto('/system/update');
  const { software } = await api('system/status');
  if (phase === 'switch') {
    const installed = await refresh(page);
    assert.equal(installed.pending_count, 0);
    await version(page, 'checkout', installed.head, 'release', '1.1');
    const preview = installed.branches.find(row => row.name === 'origin/preview');
    await page.locator('main a[href="/system/update/git"]').click();
    await page.locator('.device-update__branches').click();
    await page.locator('.device-update__branch').filter({ hasText: preview.name }).locator('.device-update__switch').click();
    await page.locator('.device-update__confirm [title="' + preview.hash + '"]').waitFor();
    await page.locator('.device-update__submit').click();
    await page.locator('.device-update[data-outcome="applied"]').waitFor();
    await version(page, 'running', software.commit, 'release', '1.0');
  } else {
    await version(page, 'running', software.commit, 'preview', '2.0');
  }
  const current = await api('system/update');
  assert.equal(current.branch, 'preview');
  assert.equal(current.head === software.commit, phase === 'restart');
  await version(page, 'checkout', current.head, 'preview', '2.0');
  assert.equal(await page.locator('.device-update__mismatch').count(), Number(phase === 'switch'));
}
