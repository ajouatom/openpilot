import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/backup/labels.ts';

function restoreTrial(api, values, label) {
  const light = 'ShowCustomBrightness';
  const volume = 'SoundVolumeAdjust';
  const skippedByUser = 'SoundVolumeAdjustEngage';
  const payload = JSON.stringify({ ...values, [skippedByUser]: 30 });
  const previous = { [volume]: '25' };
  const previews = [];
  const writes = [];
  const changes = [
    { key: light, label, current: '37', value: '42' },
    { key: volume, current: '25', value: '20' },
    { key: skippedByUser, current: '40', value: '30' },
  ];
  function respond(route) {
    const request = route.request();
    if (request.url() === api + '/previous') {
      assert.equal(request.method(), 'GET');
      return route.fulfill({ json: { values: writes.length ? previous : {} } });
    }
    assert.equal(request.method(), 'POST');
    const body = request.postDataJSON();
    if (request.url() === api + '/preview') {
      previews.push(body);
      const revision = String(previews.length);
      if (body.payload === JSON.stringify(previous)) return route.fulfill({ json: {
        changes: [{ key: volume, current: writes.length === 2 ? '20' : '35', value: previous[volume] }],
        same: 0, skipped: [], revision,
      } });
      assert.equal(body.payload, payload);
      // The unselected setting still differs after the first write.
      return route.fulfill({ json: {
        changes: changes.slice(writes.length), same: writes.length, skipped: ['LegacySetting'], revision,
      } });
    }
    assert.equal(request.url(), api + '/restore');
    writes.push(body);
    if (writes.length === 1) return route.fulfill({
      status: 500, contentType: 'application/problem+json', json: {
        type: 'about:blank', title: 'Internal Server Error', status: 500, request_id: '15',
        code: 'PARTIAL_FAILURE', result: { applied: [light], failed: [volume], incomplete: false },
      },
    });
    if (writes.length === 2) return route.fulfill({ json: { applied: [volume], failed: [], incomplete: false, history_failed: true } });
    if (writes.length === 4) return route.abort();
    return route.fulfill({
      status: 409, contentType: 'application/problem+json',
      json: { type: 'about:blank', title: 'Conflict', status: 409, request_id: '16', code: 'CONFLICT' },
    });
  }
  return { respond, payload, previous, previews, writes, light, volume, skippedByUser };
}

async function checkRestore(page, field, shot, trial, base, t) {
  const { payload, previous, previews, writes, light, volume } = trial;
  const button = id => field(id).locator('button');
  const boxes = field('change').getByRole('checkbox');
  const dialog = page.locator('dialog[open]');
  const close = async () => {
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
  };
  await button('previous').click();
  await field('no-previous').waitFor();
  assert.equal(previews.length, 0);
  await close();
  await field('previous').locator('button:focus').waitFor();
  await button('restore-file').click();
  await field('upload').setInputFiles({ name: 'restore.json', mimeType: 'application/json', buffer: Buffer.from(payload) });
  // A fresh comparison starts with every change selected.
  await boxes.nth(2).waitFor();
  assert.ok(await field('all').getByRole('checkbox').isChecked());
  await field('all').getByRole('checkbox').press('Space');
  assert.ok(await button('restore').isDisabled());
  await field('all').getByRole('checkbox').press('Space');
  await boxes.nth(2).press('Space');
  assert.deepEqual(await boxes.evaluateAll(inputs => inputs.map(input => input.checked)), [true, true, false]);
  await button('restore').press('Enter');
  await button('confirm').waitFor();
  await field('summary').and(page.locator(':focus')).waitFor();
  assert.equal(await boxes.count(), 0);
  const review = await dialog.innerText();
  assert.ok(review.includes(volume) && !review.includes(trial.skippedByUser));
  await shot('backup-confirm');
  await dialog.getByRole('button', { name: t.back }).click();
  assert.deepEqual(await boxes.evaluateAll(inputs => inputs.map(input => input.checked)), [true, true, false]);
  assert.equal(writes.length, 0);
  await button('restore').press('Enter');
  await button('confirm').press('Enter');
  await field('result').and(page.locator('[data-applied="1"][data-failed="1"]')).waitFor();
  await button('retry').waitFor();
  assert.deepEqual(previews, [{ payload }, { payload }]);
  assert.deepEqual(writes, [{ payload, keys: [light, volume], expected_revision: '1' }]);
  assert.ok(await boxes.isChecked());
  assert.match(await field('change').innerText(), /SoundVolumeAdjust/);
  await shot('backup-partial');
  await button('retry').click();
  await button('confirm').waitFor();
  assert.equal(writes.length, 1);
  await button('confirm').click();
  await field('result').and(page.locator('[data-applied="1"][data-failed="0"]')).waitFor();
  await field('history-error').waitFor();
  assert.deepEqual(writes[1], { payload, keys: [volume], expected_revision: '2' });
  assert.equal(await boxes.count(), 0);
  await close();

  // A previous copy must go through comparison and confirmation like an imported file.
  await button('previous').click();
  await boxes.waitFor();
  assert.ok(await boxes.isChecked());
  assert.equal(writes.length, 2);
  const copy = { payload: JSON.stringify(previous) };
  assert.deepEqual(previews, [{ payload }, { payload }, copy]);
  if (page.viewportSize().width === 320) {
    await button('restore').click();
    await button('confirm').click();
    await field('warning').waitFor();
    await field('change').getByText(volume + ' · 35 → 25', { exact: true }).waitFor();
    assert.deepEqual(writes[2], { ...copy, keys: [volume], expected_revision: '3' });
    assert.deepEqual(previews.slice(3), [copy]);
    assert.ok(!(await boxes.isChecked()) && await button('restore').isDisabled());
    await shot('backup-conflict');
    assert.equal(writes.length, 3);
    // A lost response triggers one comparison, never a second submission.
    await boxes.press('Space');
    await button('restore').click();
    await button('confirm').click();
    await field('warning').filter({ hasText: t.unknown }).waitFor();
    await boxes.waitFor();
    assert.ok(!(await boxes.isChecked()) && await button('restore').isDisabled());
    assert.deepEqual(previews.slice(4), [copy]);
    assert.equal(writes.length, 4);

    // Leaving before confirmation returns must not expose a pre-restore settings snapshot.
    const path = base + '/api/v1/system/backup/restore';
    const pending = Promise.withResolvers();
    await page.route(path, async route => {
      await pending.promise;
      await route.fulfill({ json: { applied: [volume], failed: [], incomplete: false } });
    }, { times: 1 });
    await boxes.press('Space');
    await button('restore').click();
    try {
      const [write] = await Promise.all([page.waitForRequest(path), button('confirm').click()]);
      assert.deepEqual(write.postDataJSON(), { ...copy, keys: [volume], expected_revision: '5' });
      await page.keyboard.press('Escape');
      await page.locator('nav a[href="/settings"]:visible').click();
      await page.locator('main [aria-busy=true]').waitFor();
      await page.route(base + '/api/v1/settings/snapshot', route => route.continue(), { times: 1 });
    } finally {
      pending.resolve();
    }
    await page.locator('main .device-settings__title').waitFor();
  }
}

async function checkSteering(page, base, field, shot, t) {
  const path = base + '/api/v1/system/steering-summary';
  const summary = { schema: 'test', scale: 1000000, fields: ['n'], horizons_ms: [200], groups: ['entry'], totals: [[1]] };
  let status = 200;
  let calls = 0;
  const respond = route => {
    assert.equal(route.request().method(), 'POST');
    calls++;
    return status === 200 ? route.fulfill({ json: summary }) : route.fulfill({
      status, contentType: 'application/problem+json',
      json: { type: 'about:blank', title: 'Error', status, request_id: '15', code: 'UNAVAILABLE' },
    });
  };
  await page.route(path, respond);
  try {
    const dialog = page.locator('dialog[open]');
    await field('steering').locator('button').click();
    await dialog.getByText(t.steering.save).waitFor();
    assert.equal(calls, 0);
    await shot('backup-steering');
    const save = dialog.getByRole('button', { name: t.steering.confirm, exact: true });
    for (const [code, key] of [[403, 'permission'], [404, 'empty'], [409, 'offroad'], [422, 'failed']]) {
      status = code;
      await save.click();
      await field('steering-error').filter({ hasText: t.steering[key] }).waitFor();
    }
    status = 200;
    const [download] = await Promise.all([page.waitForEvent('download'), save.click()]);
    assert.equal(download.suggestedFilename(), 'carrot-steering.json');
    assert.deepEqual(JSON.parse(await readFile(await download.path(), 'utf8')), summary);
    await dialog.waitFor({ state: 'hidden' });
    assert.equal(calls, 5);
  } finally {
    await page.unroute(path, respond);
  }
}

export async function checkBackup(page, base, checkAccessibility) {
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/system/backup';
  const values = { ShowCustomBrightness: 42, SoundVolumeAdjust: 20, LegacySetting: 1 };
  const label = { title: { ko: '화면 밝기', en: 'Screen brightness', zh: '屏幕亮度' }, default: 100, display_unit: 'percent' };
  const json = JSON.stringify(values);
  // CQR4 encoded from the same synthetic values, including a key the device no longer knows.
  const payload = 'CQR4:6BFGPC0PNOFF%J6JRU15LU-HED4EH52W6T1030B25:D868CB55E654';
  const damaged = payload.slice(0, -1) + '0';
  const previews = [];
  let trial;
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features.push('download_backup', 'get_backup_qr', 'preview_backup', 'export_steering_summary');
    if (trial) data.supported_features.push('restore_backup', 'previous_backup');
    return route.fulfill({ json: data });
  };
  const endpoint = url => url.href.startsWith(api) || url.href.startsWith(base + '/api/v1/settings/');
  const respond = async route => {
    const request = route.request();
    assert.ok(!(await request.headerValue('authorization')) && !(await request.headerValue('cookie')));
    // The page reads its settings ahead of their first visit.
    if (request.url() === base + '/api/v1/settings/snapshot') return route.fallback();
    if (trial) return trial.respond(route);
    if (request.url() === api) {
      assert.equal(request.method(), 'GET');
      return route.fulfill({ json: values });
    }
    if (request.url() === api + '/qr') {
      assert.equal(request.method(), 'GET');
      return route.fulfill({ json: { payload, count: Object.keys(values).length } });
    }
    assert.equal(request.url(), api + '/preview');
    assert.equal(request.method(), 'POST');
    const body = request.postDataJSON();
    previews.push(body);
    if (body.payload === damaged) return route.fulfill({
      status: 400, contentType: 'application/problem+json',
      json: { type: 'about:blank', title: 'Bad Request', status: 400, request_id: '14', code: 'INVALID_REQUEST' },
    });
    return route.fulfill({ json: {
      changes: [{ key: 'ShowCustomBrightness', label, current: '37', value: '42' }], same: 1, skipped: ['LegacySetting'],
    } });
  };
  const field = id => page.locator('[data-backup="' + id + '"]');
  const shot = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'),
    });
  };
  await page.route(capabilities, features, { times: 1 });
  await page.route(endpoint, respond);
  try {
    await page.goto(base + '/system/backup');
    const file = field('backup-file').locator('a');
    assert.equal(await file.evaluate(link => link.href), base + '/download/params_backup.json');
    const lang = await page.locator('html').getAttribute('lang');
    const t = labels[lang];
    assert.ok(await file.evaluate(link => link.hasAttribute('download')));
    assert.deepEqual(await page.locator('main .system-row').evaluateAll(rows => rows.map(row => row.dataset.backup)),
      ['backup-file', 'restore-file', 'qr-backup', 'qr-restore', 'copy-values', 'view-values', 'steering']);
    const row = id => field(id).locator('button');
    const close = async () => {
      await page.keyboard.press('Escape');
      await page.locator('dialog[open]').waitFor({ state: 'hidden' });
    };
    await shot('backup');
    await checkSteering(page, base, field, shot, t);
    for (const id of ['copy-values', 'view-values']) {
      await row(id).click();
      await field('values').waitFor();
      assert.deepEqual(JSON.parse(await field('values').inputValue()), values);
      // Plain HTTP has no clipboard API, so the text stays selectable when copying is refused.
      if (id === 'copy-values') await page.locator('dialog[open] [role=status]').filter({ hasText: t.copied }).or(
        page.locator('dialog[open] [role=status]').filter({ hasText: t.manual })).waitFor();
      await close();
      await field(id).locator('button:focus').waitFor();
    }
    await row('qr-backup').click();
    await field('image').waitFor();
    const src = await field('image').evaluate(async image => {
      await image.decode();
      return image.currentSrc;
    });
    assert.ok(src.startsWith('blob:' + base + '/'));
    assert.match(await field('png').getAttribute('href'), /^data:image\/png;base64,/);
    assert.equal(await field('payload').inputValue(), payload);
    await shot('backup-qr');
    const [download] = await Promise.all([page.waitForEvent('download'), field('png').click()]);
    const png = await readFile(await download.path());
    await close();

    // Reject broken images locally, then send only the text decoded from the downloaded PNG.
    await row('qr-restore').click();
    // Phones offer the camera. A live preview would need HTTPS.
    const touch = await page.evaluate(() => matchMedia('(any-pointer: coarse)').matches);
    assert.equal(await field('camera').count(), touch ? 1 : 0);
    if (touch) assert.equal(await field('camera').getAttribute('capture'), 'environment');
    await shot('backup-scan');
    await field('scan').setInputFiles({ name: 'broken.png', mimeType: 'image/png', buffer: png.subarray(0, 8) });
    await field('error').filter({ hasText: t.imageError }).waitFor();
    assert.equal(previews.length, 0);
    await field('scan').setInputFiles({ name: 'backup.png', mimeType: 'image/png', buffer: png });
    await field('summary').filter({ hasText: t.summary.replace(/\{\w+\}/g, '1') }).waitFor();
    assert.deepEqual((await field('change').innerText()).split(/\n+/), [label.title[lang === 'zh-Hans' ? 'zh' : lang], 'ShowCustomBrightness · 37 → 42']);
    await field('skipped').locator('summary').click();
    assert.match(await field('skipped').innerText(), /LegacySetting/);
    await shot('backup-preview');

    await field('another').locator('button').click();
    await field('summary').waitFor({ state: 'hidden' });
    await field('text').fill(damaged);
    await field('preview').locator('button').click();
    await field('error').filter({ hasText: t.invalid }).waitFor();
    assert.equal(await field('change').count(), 0);
    await shot('backup-error');
    await close();
    await row('restore-file').click();
    assert.ok(!(await field('upload').getAttribute('accept')).includes('image/'));
    await field('upload').setInputFiles({ name: 'backup.json', mimeType: 'application/json', buffer: Buffer.from(json) });
    await field('summary').waitFor();
    assert.equal(await field('error').isVisible(), false);
    assert.deepEqual(previews, [{ payload }, { payload: damaged }, { payload: json }]);
    assert.equal(await field('change').getByRole('checkbox').count(), 0);
    assert.equal(await field('restore').count(), 0);
    assert.equal(await field('previous').count(), 0);

    trial = restoreTrial(api, values, label);
    await page.route(capabilities, features, { times: 1 });
    await page.reload();
    await checkRestore(page, field, shot, trial, base, t);
    await page.goto(base + '/system/backup');
    await field('unsupported').waitFor();
    assert.equal(await field('backup-file').count(), 0);
  } finally {
    await page.unroute(capabilities, features);
    await page.unroute(endpoint, respond);
  }
}
