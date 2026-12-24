import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/vehicle/labels.ts';
import { labels as powerLabels } from '../apps/web/src/device/power/labels.ts';

const current = { name: 'Hyundai Ioniq 5 (with HDA II) 2022-24', platform: 'HYUNDAI_IONIQ_5' };
const same = { name: 'Hyundai Ioniq 5 (without HDA II) 2022-24', platform: current.platform };
const target = { name: 'Kia EV6 (with HDA II) 2022-24', platform: 'KIA_EV6' };
const other = { name: 'Kia EV9 (MV)', platform: 'KIA_EV9' };
const unavailable = { name: 'Kia Unknown 2099', platform: null };
const modelFirst = { name: 'CT6-2019 Advanced ACC', platform: 'CADILLAC_CT6_ACC' };

export function vehicleTrial() {
  const calls = [];
  const snapshot = {
    selected: current.name, fingerprint: current.platform, version: '0000000000000001',
    restart_required: false, vehicles: [current, same, target, other, unavailable, modelFirst],
  };
  return {
    features: ['vehicle_selection', 'select_vehicle'],
    calls, snapshot,
    respond(route, pathname) {
      assert.equal(pathname, '/api/v1/device/vehicle');
      const request = route.request();
      calls.push(request.method());
      if (request.method() === 'GET') return route.fulfill({ json: snapshot });
      assert.equal(request.method(), 'PATCH');
      if (snapshot.selected === current.name) {
        assert.deepEqual(request.postDataJSON(), { name: target.name, version: snapshot.version });
        Object.assign(snapshot, { selected: target.name, version: '0000000000000002', restart_required: true });
        return route.fulfill({ json: snapshot });
      }
      if (request.postDataJSON().name === same.name) {
        assert.deepEqual(request.postDataJSON(), { name: same.name, version: snapshot.version });
        Object.assign(snapshot, { selected: same.name, version: '0000000000000003', restart_required: false });
        return route.fulfill({ json: snapshot });
      }
      // A different client changed the pending selection after the last read.
      assert.deepEqual(request.postDataJSON(), { name: current.name, version: snapshot.version });
      Object.assign(snapshot, { selected: other.name, version: '0000000000000003' });
      return route.fulfill({ status: 409 });
    },
  };
}

export async function checkVehicle(page, base, trial, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const url = base + '/system/vehicle';
  const width = page.viewportSize().width;
  const powerUrl = base + '/api/v1/system/power/';
  const powerCalls = [];
  const reboot = { action: 'reboot', count: 1, skipped: 0 };
  const ticket = 'e'.repeat(32);
  const respond = route => {
    const request = route.request();
    assert.equal(request.method(), 'POST');
    assert.deepEqual(trial.calls, ['GET', 'PATCH', 'GET'], 'wait for the saved selection to be read back');
    if (request.url() === powerUrl + 'preview') {
      assert.deepEqual(request.postDataJSON(), { action: reboot.action });
      powerCalls.push('preview');
      if (width === 844) return route.fulfill({ status: 409 });
      return route.fulfill({ json: { ...reboot, ticket } });
    }
    assert.equal(request.url(), powerUrl + 'apply');
    assert.deepEqual(request.postDataJSON(), { action: reboot.action, ticket });
    powerCalls.push('apply');
    return route.fulfill({ json: { ...reboot, applied: 1, requested: true } });
  };
  await page.route(powerUrl + '**', respond);
  trial.features.push('preview_power', 'apply_power');
  assert.deepEqual(trial.calls, []);
  await page.goto(url);
  const panel = page.locator('dialog.vehicle-picker[open]');
  await panel.waitFor();
  const lang = await page.locator('html').getAttribute('lang');
  const t = labels[lang];
  const power = powerLabels[lang];
  const search = panel.getByRole('searchbox', { name: t.search });
  const option = name => panel.locator('.app-sheet-option').filter({ has: page.getByText(name, { exact: true }) });
  const picker = panel;
  const toast = message => page.locator('.cw-toast[data-open=true]').filter({ hasText: message }).waitFor();
  const action = name => picker.locator('.cw-dialog__foot').getByRole('button', { name, exact: true });
  const feedback = message => panel.getByRole('status').filter({ hasText: message }).waitFor();
  const row = page.locator('main a[href="/system/vehicle"]');
  const selection = async vehicle => {
    const selected = panel.locator('.app-sheet-option[aria-pressed="true"]');
    await selected.getByText(vehicle.name, { exact: true }).waitFor();
    await selected.getByText(t.selected, { exact: true }).waitFor();
    assert.equal(await panel.getByText(vehicle.platform ?? current.platform, { exact: true }).count(), 0, 'no platform code in the list');
  };
  const checkLayout = async () => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => [document.documentElement, ...document.querySelectorAll('dialog[open] .cw-dialog__body')]
      .some(el => el.scrollWidth > el.clientWidth)), false, page.url());
  };

  await selection(current);
  assert.equal(page.url(), url);
  assert.equal(await page.locator('.cw-page-back').count(), 0, 'the system home stays behind the picker');
  assert.equal(await picker.locator('.cw-dialog__foot button').count(), 0, 'no action while browsing');
  assert.ok((await row.textContent()).includes(current.name));
  assert.equal(await panel.locator('.app-sheet-option').first().getAttribute('aria-pressed'), 'true', 'the saved vehicle comes first');
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'vehicle-picker-' + width + '.png'), animations: 'disabled',
  });
  await option('Cadillac').waitFor();
  await option('Kia').getByText('3', { exact: true }).waitFor();
  await search.fill('cadillac ct6-2019');
  await option(modelFirst.name).waitFor();
  await search.clear();
  await option('Kia').click();
  await option(other.name).waitFor();
  assert.ok(await option(unavailable.name).isDisabled());
  await option(unavailable.name).getByText(t.unmapped, { exact: true }).waitFor();
  await search.fill('ioniq');
  await panel.getByText(t.empty).waitFor();
  await search.fill('ev6');
  const choice = option(target.name);
  await choice.waitFor();
  assert.equal(await option(other.name).count(), 0);
  await choice.press('Enter');
  await panel.getByText(target.name, { exact: true }).waitFor();
  await panel.getByText(target.platform, { exact: true }).waitFor();
  await panel.getByText(t.replace(current.name), { exact: true }).waitFor();
  await action(t.cancel).and(page.locator(':focus')).waitFor();
  await page.keyboard.press('Enter');
  await choice.waitFor();
  await search.clear();
  await panel.getByRole('button', { name: t.makers, exact: false }).click();
  await selection(current);
  assert.deepEqual(trial.calls, ['GET']);
  assert.deepEqual(powerCalls, []);

  await search.fill('ev6');
  await choice.click();
  await action(t.apply).waitFor();
  await checkLayout();
  await action(t.apply).click();
  // The restart question replaces the confirmation instead of stacking a second dialog.
  await panel.getByText(t.rebootPrompt, { exact: true }).waitFor();
  assert.equal(await page.locator('dialog[open]').count(), 1);
  await panel.getByText(power.disconnect, { exact: true }).waitFor();
  if (width === 844) {
    await panel.getByText(power.conflict, { exact: true }).waitFor();
    assert.ok(await action(t.reboot).isDisabled());
  } else {
    await picker.locator('.cw-dialog__foot button:enabled').nth(1).waitFor();
  }
  assert.deepEqual(powerCalls, ['preview']);
  await action(t.later).and(page.locator(':focus')).waitFor();
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'vehicle-reboot-' + width + '.png'), animations: 'disabled',
  });
  if (width === 1280) {
    await action(t.reboot).click();
    await toast(t.restarting);
  } else if (width === 844) {
    await page.keyboard.press('Escape');
    await toast(t.dvPending);
  } else {
    await page.keyboard.press('Enter');
    await toast(t.dvPending);
  }
  await picker.waitFor({ state: 'hidden' });
  await page.waitForURL(base + '/system');
  await row.filter({ hasText: target.name }).waitFor();
  assert.deepEqual(trial.calls, ['GET', 'PATCH', 'GET']);
  await row.click();
  await page.waitForURL(url);
  await selection(target);
  await page.goBack();
  await picker.waitFor({ state: 'hidden' });
  await row.and(page.locator(':focus')).waitFor();
  await page.goto(url);
  await selection(target);
  assert.deepEqual(trial.calls, ['GET', 'PATCH', 'GET', 'GET']);
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'vehicle-' + page.viewportSize().width + '.png'),
  });

  if (width === 320) {
    await search.fill('ioniq');
    await option(current.name).click();
    await action(t.apply).click();
    await feedback(t.conflict);
    await search.clear();
    await selection(other);
    assert.deepEqual(trial.calls.slice(4), ['PATCH', 'GET']);
    trial.snapshot.version = null;
    await page.reload();
    await search.fill('ev6');
    assert.ok(await choice.isDisabled());
    assert.deepEqual(trial.calls.slice(4), ['PATCH', 'GET', 'GET']);
  }
  if (width === 1280) {
    await search.fill('ioniq');
    await option(same.name).click();
    await action(t.apply).waitFor();
    await action(t.apply).click();
    await toast(t.saved);
    await picker.waitFor({ state: 'hidden' });
    await row.filter({ hasText: same.name }).click();
    await selection(same);
  }
  assert.deepEqual(powerCalls, width === 1280 ? ['preview', 'apply'] : ['preview']);
  trial.features.splice(-2);
  await page.unroute(powerUrl + '**', respond);
  await page.goto(base + '/intro');
  await page.getByText(trial.snapshot.selected, { exact: true }).waitFor();
  const launcher = page.locator('main a[href="/system/vehicle?from=intro"]');
  await launcher.click();
  await selection({ name: trial.snapshot.selected });
  await page.keyboard.press('Escape');
  await page.waitForURL(base + '/intro');
  await page.getByText(trial.snapshot.selected, { exact: true }).waitFor();
  await checkLayout();
  await launcher.click();
  await panel.waitFor();
  await page.goto(base + '/system');
}
