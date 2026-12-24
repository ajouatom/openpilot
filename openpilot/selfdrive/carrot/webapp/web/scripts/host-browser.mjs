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
  const open = async id => {
    if (await page.locator('dialog[open]').count()) await page.keyboard.press('Escape');
    await page.locator('dialog[open]').waitFor({ state: 'hidden' });
    await field(id).locator('button').click();
  };
  const json = await download(field('backup-file').locator('a'));
  assert.equal(json.name, 'params_backup.json');
  const values = JSON.parse(json.buffer);
  assert.equal(values[name], '37');
  await open('qr-backup');
  const png = await download(field('png'));
  await open('qr-restore');
  await field('scan').setInputFiles({ ...png, mimeType: 'image/png' });
  const summary = backupLabels.ko.summary.replace('{same}', String(Object.keys(values).length))
    .replace('{changed}', '0').replace('{skipped}', '0');
  await field('summary').filter({ hasText: summary }).waitFor();
  await open('restore-file');
  await field('upload').setInputFiles({ ...json, mimeType: 'application/json',
    buffer: Buffer.from(JSON.stringify({ ...values, [name]: '42' })) });
  await field('change').waitFor();
  assert.match(await field('change').innerText(), /[가-힣][^]*37 → 42/);
  async function restore(value) {
    assert.ok(await field('change').getByRole('checkbox').isChecked());
    await field('restore').locator('button').click();
    await field('confirm').locator('button').click();
    await field('result').and(page.locator('[data-applied="1"][data-failed="0"]')).waitFor();
    assert.equal((await api('settings/snapshot')).values[name], value);
  }
  await restore(42);
  await page.keyboard.press('Escape');
  const fresh = await download(field('backup-file').locator('a'));
  assert.equal(fresh.name, json.name);
  assert.equal(JSON.parse(fresh.buffer)[name], '42');
  await open('previous');
  await field('change').getByText('42 → 37').waitFor();
  await restore(37);
  console.log('Host browser passed: JSON, full QR image round trip, selective restore and undo');
}

async function chooseModel(page, api) {
  const { internal } = await api('system/models');
  const [other, newer] = internal.options.filter(item => item.id !== internal.pending);
  await page.goto('/system/models');
  const group = page.locator('[data-kind=internal]');
  const select = group.getByRole('combobox');
  await select.waitFor();
  // A separate client changes this group while the old choice is still on screen.
  await api('system/models', 'PATCH', { kind: 'internal', id: newer.id, expected: internal.pending });
  const pick = async () => {
    await select.click();
    await page.getByRole('option', { name: other.name }).click();
  };
  await pick();
  await page.getByText(models.ko.conflict).waitFor();
  await group.locator('[data-boot=pending]').filter({ hasText: newer.name }).waitFor();
  await pick();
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
  await page.waitForURL(baseURL + '/system/models?panel=onnx&lang=ko');
  const jpeg = await readFile(new URL('../apps/web/src/entities/logs/media/road-1.jpg', import.meta.url));
  assert.equal(frame.headers()['content-type'], 'image/jpeg');
  assert.equal(frame.headers()['content-length'], String(jpeg.length));
  assert.deepEqual(await frame.body(), jpeg);
  const panel = page.locator('main .device-vision[data-state=ready]');
  const src = await panel.locator('.device-vision__scene img').evaluate(async img => { await img.decode(); return img.src; });
  assert.ok(src.startsWith('blob:'));

  await panel.locator('[data-task=bsd] button').click();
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
  const [config] = await Promise.all([response('config'), panel.locator('[data-task=editor] button').click()]);
  assert.deepEqual(await config.json(), original);
  const points = page.locator('.vision-editor__scene g[data-active=true] rect');
  await points.first().waitFor();
  assert.equal(await points.count(), original.poly_left.length);
  await page.locator('.vision-editor__add').click();
  const [saved] = await Promise.all([response('config', 'POST'), page.locator('.vision-editor__save').click()]);
  const edited = await saved.json();
  assert.equal(edited.poly_left.length, original.poly_left.length + 1);
  assert.deepEqual(edited.poly_right, original.poly_right);
  // A finished save closes the editor. Restoring asks first and closes it as well.
  const editor = page.locator('.vision-editor');
  await editor.waitFor({ state: 'hidden' });
  await panel.locator('[data-task=editor] button').click();
  await points.nth(original.poly_left.length).waitFor();
  await page.locator('.vision-editor__reset').click();
  const [deleted, restored] = await Promise.all([
    response('config', 'DELETE'), response('config'), page.locator('.vision-editor__confirm').click(),
  ]);
  assert.deepEqual(await deleted.json(), { success: true });
  assert.deepEqual(await restored.json(), original);
  await editor.waitFor({ state: 'hidden' });
  console.log('Host browser passed: ONNX relay, JPEG, threshold and region save/restore');
}

async function settings(first, second, api) {
  await Promise.all([first, second].map(async page => {
    await page.goto('/system');
    await page.locator('nav a[href="/settings"]:visible').click();
    await page.locator('main [data-group$="group=DISP_BRIGHT"]').waitFor();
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
  await first.locator('main .cw-page-head__control').click();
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

  const row = page => page.locator('main [data-setting="' + name + '"]');
  await Promise.all([first, second].map(async page => {
    await page.locator('main [data-group$="group=DISP_BRIGHT"]').click();
    await row(page).locator('.setting-row__main').click();
    await page.locator('dialog[open] dd').first().filter({ hasText: '37%' }).waitFor();
  }));
  await Promise.all([first, second].map(async page => {
    await page.keyboard.press('Escape');
    await page.locator('dialog[open]').waitFor({ state: 'hidden' });
    await row(page).locator('.setting-row__main:focus').waitFor();
  }));
  await Promise.all([first.waitForResponse('/api/v1/settings/favorites'), row(first).locator('.setting-row__favorite').click()]);
  await row(first).locator('.setting-row__favorite[aria-pressed=true]').waitFor();

  // One tap on a step button is one save. The second tab still holds the older version.
  async function save(page, step, value, status, current = 42) {
    const scope = row(page);
    const [write, read] = await Promise.all([
      page.waitForResponse('/api/v1/settings/value'),
      page.waitForResponse('/api/v1/settings/snapshot'),
      scope.locator('.cw-number-field__btn').nth(step === 'increase' ? 1 : 0).click(),
    ]);
    assert.equal(write.status(), status);
    const patch = write.request().postDataJSON();
    assert.equal(patch.name, name);
    assert.equal(patch.value, value);
    assert.equal(read.status(), 200);
    const refreshed = await read.json();
    assert.equal(refreshed.values[name], current);
    assert.deepEqual(refreshed.favorites, [name]);
    if (status === 200) assert.equal(await scope.getByRole('alert').count(), 0);
    else await scope.getByRole('alert').filter({ hasText: labels.conflict }).waitFor();
    await scope.locator('.cw-number-field__readout').getByText(String(current), { exact: true }).waitFor();
    return { before: patch.expected_version, after: refreshed.versions[name] };
  }
  const winner = await save(first, 'increase', 42, 200);
  assert.notEqual(winner.before, winner.after);
  assert.deepEqual(await save(second, 'decrease', 32, 409), winner);

  const profile = (await api('settings/profiles')).profiles.find(row => row.name === '출발 전');
  assert.ok(profile);
  const detail = await api('settings/profiles/' + profile.id);
  assert.equal(detail.values[name], 37);
  assert.equal(detail.current[name], 42);
  const audit = await api('settings/audit');
  assert.equal(audit.comparison, 'different');
  assert.deepEqual(audit.differences.map(({ name, prev, next }) => [name, prev, next]), [[name, 37, 42]]);
  const { changes, check } = await api('settings/history');
  assert.deepEqual([check.checked, check.broken_at], [3, null]);
  assert.deepEqual(changes.map(({ name, source, prev, next }) => [name, source, prev, next]), [
    [name, 'web_ui', 37, 42], [name, 'restore', 42, 37], [name, 'restore', 37, 42],
  ]);
  await checkInlineSettings(first, second, save, name);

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
  // The trial host has no camera, and the picture and volume settings open next to its state.
  // The address editor has its own tests. Here the older clear button removes both stored keys.
  const [capabilities, camera] = ['capabilities', 'drive/diagnostics'].map(path => baseURL + '/api/v1/' + path);
  await first.route(capabilities, async route => {
    const caps = await (await route.fetch()).json();
    const rest = caps.supported_features.filter(name => !name.endsWith('_upload_target'));
    return route.fulfill({ json: { ...caps, supported_features: [...rest, 'read_camera_status'] } });
  });
  await first.route(camera, route => route.fulfill({
    json: { phase: 'idle', camera: 'waiting', signaling: false, elapsed_s: 0, events: [] },
  }));
  await exercisePreferences(first, baseURL);
  await first.unroute(capabilities);
  await first.unroute(camera);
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

async function openVersions(page) {
  await page.locator('main a[href="/system/update/git"]').click();
  await page.locator('.device-update__info > summary').click();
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
  const release = page.locator('.maintenance-release');
  await release.getByText(updateLabels.ko.nextVersion('v1.1'), { exact: true }).waitFor();
  await release.getByText(updateLabels.ko.changes(report.pending_count), { exact: true }).waitFor();
  await openVersions(page);
  await page.locator('.device-update__worktree').getByText(updateLabels.ko.worktree(0, 0)).waitFor();
  await version(page, 'running', report.head, 'release', '1.0');
  await version(page, 'checkout', report.head, 'release', '1.0');
  await version(page, 'remote', report.target, 'origin/release', '1.1');
  const build = (await api('capabilities')).server_build_id;
  await page.locator('dd[data-version="build"]').filter({ hasText: build }).waitFor();
  await page.goBack();
  const system = page.locator('nav a[href="/system"]:visible');
  assert.equal(await system.locator('.app-nav__count').innerText(), String(report.pending_count));
  assert.equal(await system.getAttribute('aria-description'), pending);
  await page.locator('nav a[href="/settings"]:visible').click();
  await page.locator('.app-notifications').click();
  const notice = page.locator('dialog[open] [data-job-id="update"]');
  await notice.locator('.notification-center__toggle').click();
  await notice.locator('.notification-result__open').click();
  await page.waitForURL('/system/update');
  await page.locator('.device-update__install:enabled').waitFor();
}

async function verifyBranch(page, api) {
  await page.goto('/system/update');
  const { software } = await api('system/status');
  if (phase === 'switch') {
    const installed = await refresh(page);
    assert.equal(installed.pending_count, 0);
    const preview = installed.branches.find(row => row.name === 'origin/preview');
    await openVersions(page);
    await version(page, 'checkout', installed.head, 'release', '1.1');
    await page.goBack();
    await page.locator('.device-update__branches').click();
    await page.locator('button.device-update__switch').filter({ hasText: 'preview' }).click();
    await page.locator('.device-confirm__message').filter({ hasText: preview.hash.slice(0, 9) }).waitFor();
    await page.locator('.device-confirm__submit').click();
    await page.locator('.device-update[data-outcome="applied"]').waitFor();
    await openVersions(page);
    await version(page, 'running', software.commit, 'release', '1.0');
  } else {
    await openVersions(page);
    await version(page, 'running', software.commit, 'preview', '2.0');
  }
  const current = await api('system/update');
  assert.equal(current.branch, 'preview');
  assert.equal(current.head === software.commit, phase === 'restart');
  await version(page, 'checkout', current.head, 'preview', '2.0');
  assert.equal(await page.locator('.device-update__mismatch').count(), Number(phase === 'switch'));
}
