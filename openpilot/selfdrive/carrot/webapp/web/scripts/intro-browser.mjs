import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { checkUnsupportedSystem } from './system-browser.mjs';

const kia = { name: 'Kia EV6 (with HDA II) 2022-24', platform: 'KIA_EV6' };
const toyota = { name: 'Toyota Corolla 2020-22', platform: 'TOYOTA_COROLLA_TSS2' };
const payload = JSON.stringify({ ShowCustomBrightness: 42, SoundVolumeAdjust: 20 });

function introTrial() {
  const state = { completed: false, completed_at: 0, reason: 'fresh_install', should_show: true, revision: '0000000000000001' };
  const vehicle = { vehicles: [kia, toyota], fingerprint: kia.platform, version: '0000000000000010', restart_required: false };
  const writes = [];
  const reads = [];
  const trial = { state, vehicle, writes, reads, failure: undefined, backupRevision: 'backup-1', respond };
  async function respond(route) {
    const request = route.request();
    const path = new URL(request.url()).pathname;
    if (request.method() === 'GET') {
      if (path === '/api/v1/capabilities') {
        const data = await (await route.fetch()).json();
        data.supported_features.push('intro_state', 'complete_intro', 'vehicle_selection', 'select_vehicle', 'preview_backup');
        return route.fulfill({ json: data });
      }
      if (path === '/api/v1/intro/state') {
        reads.push(state.revision);
        return route.fulfill({ json: state });
      }
      if (path === '/api/v1/device/vehicle') return route.fulfill({ json: vehicle });
      return route.fallback();
    }
    // No standalone vehicle, settings, restore or restart writes are permitted.
    assert.equal(request.method(), 'POST');
    if (path === '/api/v1/system/backup/preview') {
      assert.deepEqual(request.postDataJSON(), { payload });
      return route.fulfill({ json: {
        changes: [
          { key: 'ShowCustomBrightness', current: '37', value: '42' },
          { key: 'SoundVolumeAdjust', current: '25', value: '20' },
        ], same: 0, skipped: [], revision: trial.backupRevision,
      } });
    }
    assert.equal(path, '/api/v1/intro/complete');
    const body = request.postDataJSON();
    assert.equal(body.expected_revision, state.revision);
    writes.push(body);
    state.revision = String(writes.length + 1).padStart(16, '0');
    if (trial.failure === 'conflict') {
      trial.failure = undefined;
      trial.backupRevision = 'backup-2';
      return route.fulfill({ status: 409 });
    }
    if (trial.failure === 'partial') {
      trial.failure = undefined;
      vehicle.version = '0000000000000011';
      Object.assign(state, { completed: false, completed_at: 0, reason: 'in_progress', should_show: true });
      return route.fulfill({ status: 500, contentType: 'application/problem+json', json: {
        type: 'about:blank', title: 'Internal Server Error', status: 500, request_id: '5',
        code: 'PARTIAL_FAILURE', result: { applied: ['HyundaiCameraSCC'], failed: ['CanfdHDA2'], incomplete: false },
      } });
    }
    const reason = { new: 'user_finished', restore: 'restored_file', skip: 'skipped' }[body.setup.kind];
    Object.assign(state, { completed: true, completed_at: 1700000000 + writes.length, reason, should_show: false });
    const applied = body.setup.kind === 'new' ? [
      'HyundaiCameraSCC', 'SpeedFromPCM', 'DriverMonitoringMode', 'EnableRadarTracks', 'EnableCornerRadar',
      'AutoCruiseControl', 'AutoEngage', ...(body.setup.hda == null ? [] : ['CanfdHDA2']), 'CarSelected3',
    ] : body.setup.backup?.keys ?? [];
    return route.fulfill({ json: { applied, failed: [], incomplete: false } });
  }
  return trial;
}

export async function checkIntro(page, base, checkAccessibility) {
  const trial = introTrial();
  const { writes, reads, vehicle, state } = trial;
  const width = page.viewportSize().width;
  const api = base + '/api/v1/**';
  const url = base + '/intro';
  const step = name => page.locator('.intro-step[data-step="' + name + '"]')
    .locator(name === 'welcome' ? 'button.intro-next' : 'h1').waitFor();
  const action = name => page.locator('button.intro-' + name);
  const next = () => action('next').click();
  const options = page.locator('.intro-options .intro-option');
  const shot = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'intro-' + name + '-' + width + '.png'), animations: 'disabled',
    });
  };
  async function review(car, capture = false) {
    await next();
    await step('car');
    if (capture) await page.locator('[data-maker=Kia]').click();
    else await page.getByRole('searchbox').fill(car === kia ? 'ev6' : 'corolla');
    await page.locator('button[data-vehicle="' + car.name + '"]').press('Enter');
    if (capture) await shot('car');
    await next();
    if (car === kia) {
      await step('hda');
      await options.nth(1).click();
      if (capture) await shot('hda');
      await next();
    }
    await step('control');
    await options.nth(car === kia ? 0 : 2).click();
    if (capture) await shot('control');
    await next();
    await step('legal');
    if (capture) await shot('legal');
    await next();
    await step('review');
    const rows = page.locator('.intro-summary dd');
    assert.equal(await rows.count(), car === kia ? 3 : 2);
    assert.equal(await rows.first().innerText(), car.name);
  }
  async function submit(setup, failure) {
    const before = writes.length;
    const expected_revision = state.revision;
    trial.failure = failure;
    await action('apply').click();
    if (failure) {
      const alert = page.locator('[role=alert][data-result=' + failure + ']');
      await alert.waitFor();
      if (failure === 'partial') assert.match(await alert.innerText(), /CanfdHDA2/);
      assert.equal(await action('apply').and(page.locator(':enabled')).count(), 0);
      await shot(failure);
      await action('retry').click();
      await step(setup.kind === 'restore' ? 'restore' : 'car');
      assert.ok(await action('next').isDisabled());
    } else {
      await step('done');
    }
    assert.deepEqual(writes.slice(before), [{ expected_revision, setup }]);
    assert.equal(reads.at(-1), state.revision, 'verify device state after submission');
  }
  await page.route(api, trial.respond);
  try {
    // Existing installations may have no completion marker. Respect should_show.
    await page.goto(base + '/system');
    await checkUnsupportedSystem(page);
    Object.assign(state, { should_show: false, reason: 'setting_changed' });
    await page.goto(base + '/');
    await page.waitForURL(base + '/system');
    await checkUnsupportedSystem(page);
    assert.equal(reads.length, 1);
    Object.assign(state, { should_show: true, reason: 'fresh_install' });
    await page.goto(base + '/');
    await step('welcome');
    const vehicleLink = page.locator('main a[href="/system/vehicle?from=intro"]');
    await vehicleLink.waitFor();
    await shot('welcome');
    if (width === 320) {
      await vehicleLink.click();
      await page.locator('.vehicle-panel').waitFor();
      await page.locator('main .cw-page-back[href="/intro"]').click();
      await step('welcome');
    }

    const preferences = () => page.evaluate(() => [
      localStorage.getItem('cw-device-locale'), localStorage.getItem('cw-device-theme-mode'),
    ]);
    const original = await preferences();
    const beforePreview = reads.length;
    await page.goto(url + '?preview=1');
    await step('welcome');
    await page.locator('.intro-lang[aria-pressed=false]').first().click();
    await page.locator('.intro-theme-toggle').click();
    assert.equal(await action('skip').count(), 0);
    await review(toyota);
    await page.locator('.intro-preview-done').waitFor();
    assert.equal(await action('apply').count(), 0);
    await page.goBack();
    await step('legal');
    await page.goForward();
    await step('review');
    assert.equal(new URL(page.url()).searchParams.get('preview'), '1');
    await shot('preview');
    await page.reload();
    await step('welcome');
    await page.locator('.intro-preview').waitFor();
    if (width === 320) {
      await action('restore').click();
      await page.locator('[data-backup=text]').fill(payload);
      await page.locator('[data-backup=preview] button').click();
      await page.locator('[data-backup=change]').getByRole('checkbox').first().press('Space');
      await page.locator('[data-backup=confirm] button').click();
      await next();
      await step('legal');
      await next();
      await step('review');
      await page.locator('.intro-preview-done').waitFor();
      assert.equal(await action('apply').count(), 0);
    }
    assert.deepEqual(writes, []);
    assert.deepEqual(await preferences(), original);
    assert.equal(reads.length, beforePreview);

    await page.goto(url);
    await step('welcome');
    await action('skip').click();
    await step('skip');
    await action('back').click();
    await step('welcome');
    await page.goForward();
    await step('skip');
    await page.goBack();
    await step('welcome');
    assert.deepEqual(writes, []);
    if (width === 1280) {
      await action('skip').click();
      await step('skip');
      const expected_revision = state.revision;
      await action('confirm-skip').click();
      await page.waitForURL(base + '/system');
      await checkUnsupportedSystem(page);
      assert.deepEqual(writes, [{ expected_revision, setup: { kind: 'skip' } }]);
      await page.goto(url);
      await step('welcome');
      assert.equal(await action('skip').count(), 0);
    }
    const beforeSetup = writes.length;
    await review(kia, true);
    await shot('review');
    assert.equal(writes.length, beforeSetup);
    const hkg = () => ({ kind: 'new', vehicle: { name: kia.name, version: vehicle.version }, preset: 'radar_long', hda: true });
    if (width === 320) {
      await submit(hkg(), 'partial');
      // Keep the earlier choices, but require confirmation against the newer vehicle version.
      await page.locator('button[data-vehicle="' + kia.name + '"]').click();
      await next();
      await step('hda');
      assert.equal(await options.nth(1).getAttribute('aria-pressed'), 'true');
      await next();
      await step('control');
      assert.equal(await options.first().getAttribute('aria-pressed'), 'true');
      await next();
      await step('legal');
      await next();
      await step('review');
    }
    await submit(hkg());
    await shot('done');
    await page.locator('.intro-step a[href="/"]').click();
    await page.waitForURL(base + '/system');
    await checkUnsupportedSystem(page);
    if (width === 320) {
      // A second browser with no saved menu or setup history still sees a configured device.
      const fresh = await page.context().browser().newPage();
      try {
        const before = reads.length;
        fresh.setDefaultTimeout(8000);
        await fresh.route(api, trial.respond);
        await fresh.goto(base + '/');
        await fresh.locator('main a[href$="group=ATC_GENERAL"]').waitFor();
        assert.equal(fresh.url(), base + '/settings');
        assert.deepEqual(reads.slice(before), [state.revision]);
      } finally {
        await fresh.close();
      }
    }

    // Explicit setup is available even after completion. Select only one changed key.
    await page.goto(url);
    await step('welcome');
    await action('restore').click();
    await step('restore');
    await page.locator('[data-backup=upload]').setInputFiles({
      name: 'setup.json', mimeType: 'application/json', buffer: Buffer.from(payload),
    });
    await page.locator('[data-backup=summary]').waitFor();
    assert.ok(await action('next').isDisabled());
    await page.locator('[data-backup=change]').getByRole('checkbox').first().press('Space');
    await shot('restore');
    await page.locator('[data-backup=confirm] button').click();
    await next();
    await step('legal');
    await next();
    await step('review');
    assert.deepEqual(await page.locator('.intro-summary dt').allInnerTexts(), ['ShowCustomBrightness']);
    assert.match(await page.locator('.intro-summary dd').innerText(), /37 → .*42/);
    await shot('restore-review');
    const restore = () => ({
      kind: 'restore', backup: { payload, keys: ['ShowCustomBrightness'], expected_revision: trial.backupRevision },
    });
    if (width === 844) {
      await submit(restore(), 'conflict');
      await page.locator('[data-backup=confirmed]').waitFor();
      await page.locator('[data-backup=recompare] button').click();
      await page.locator('[data-backup=change]').getByRole('checkbox').first().press('Space');
      await page.locator('[data-backup=confirm] button').click();
      await next();
      await step('legal');
      await next();
      await step('review');
    }
    await submit(restore());
    if (width === 844) {
      await page.goto(url);
      await step('welcome');
      await review(toyota);
      await submit({ kind: 'new', vehicle: { name: toyota.name, version: vehicle.version }, preset: 'stock' });
    }
  } finally {
    await page.unroute(api, trial.respond);
  }
}
