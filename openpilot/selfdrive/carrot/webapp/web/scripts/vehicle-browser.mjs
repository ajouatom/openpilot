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
  const panel = page.locator('.vehicle-panel');
  await panel.waitFor();
  const lang = await page.locator('html').getAttribute('lang');
  const t = labels[lang];
  const power = powerLabels[lang];
  const search = panel.getByRole('searchbox', { name: t.search });
  const option = name => panel.locator('.app-sheet-option').filter({ has: page.getByText(name, { exact: true }) });
  const dialog = page.getByRole('dialog', { name: t.confirm });
  const action = name => dialog.getByRole('button', { name, exact: true });
  const feedback = message => panel.getByRole('status').filter({ hasText: message }).waitFor();
  const selection = async (vehicle, pending) => {
    const rows = panel.locator('.system-row');
    const selected = rows.filter({ hasText: t.selected });
    await selected.getByText(vehicle.name, { exact: true }).waitFor();
    await rows.filter({ hasText: t.fingerprint }).getByText(current.platform, { exact: true }).waitFor();
    assert.equal(await selected.getByText(t.dvPending, { exact: true }).isVisible(), pending);
  };
  const checkLayout = async () => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, page.url());
  };

  await selection(current, false);
  assert.equal(page.url(), url);
  await checkLayout();
  await option('Cadillac').waitFor();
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
  await dialog.getByText(target.name, { exact: true }).waitFor();
  await dialog.getByText(target.platform, { exact: true }).waitFor();
  await dialog.getByText(t.dvPending, { exact: true }).waitFor();
  assert.ok(await action(t.cancel).evaluate(button => button === document.activeElement));
  await page.keyboard.press('Enter');
  await dialog.waitFor({ state: 'hidden' });
  await selection(current, false);
  assert.deepEqual(trial.calls, ['GET']);
  assert.deepEqual(powerCalls, []);

  await choice.click();
  await action(t.save).waitFor();
  await checkLayout();
  await action(t.save).click();
  const prompt = page.getByRole('dialog', { name: power.actions.reboot[0] });
  const confirm = prompt.getByRole('button', { name: power.actions.reboot[1], exact: true });
  const cancel = prompt.getByRole('button', { name: power.cancel, exact: true });
  await prompt.getByText(power.disconnect, { exact: true }).waitFor();
  if (width === 844) {
    await prompt.getByText(power.conflict, { exact: true }).waitFor();
    assert.equal(await confirm.count(), 0);
  } else {
    await confirm.waitFor();
  }
  assert.deepEqual(powerCalls, ['preview']);
  assert.ok(await cancel.evaluate(button => button === document.activeElement));
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'vehicle-reboot-' + width + '.png'), animations: 'disabled',
  });
  if (width === 1280) {
    await confirm.click();
    await panel.locator('[data-power-state="requested"]').getByText(power.requested, { exact: false }).waitFor();
  } else if (width === 844) {
    await page.goBack();
  } else {
    await page.keyboard.press('Enter');
  }
  await prompt.waitFor({ state: 'hidden' });
  await feedback(t.saved);
  await selection(target, true);
  assert.equal(await choice.getAttribute('aria-pressed'), 'true');
  assert.deepEqual(trial.calls, ['GET', 'PATCH', 'GET']);
  await page.reload();
  await selection(target, true);
  assert.deepEqual(trial.calls, ['GET', 'PATCH', 'GET', 'GET']);
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'vehicle-' + page.viewportSize().width + '.png'),
  });

  if (width === 320) {
    await search.fill('ioniq');
    await option(current.name).click();
    await action(t.save).click();
    await feedback(t.conflict);
    await selection(other, true);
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
    await action(t.save).waitFor();
    assert.equal(await dialog.getByText(t.dvPending, { exact: true }).count(), 0);
    await action(t.save).click();
    await feedback(t.saved);
    await selection(same, false);
  }
  assert.deepEqual(powerCalls, width === 1280 ? ['preview', 'apply'] : ['preview']);
  trial.features.splice(-2);
  await page.unroute(powerUrl + '**', respond);
  await page.goto(base + '/intro');
  await page.getByText(trial.snapshot.selected, { exact: true }).waitFor();
  const picker = page.locator('main a[href="/system/vehicle?from=intro"]');
  await picker.click();
  await selection({ name: trial.snapshot.selected }, trial.snapshot.restart_required);
  await page.locator('main .cw-page-back[href="/intro"]').click();
  await page.getByText(trial.snapshot.selected, { exact: true }).waitFor();
  await checkLayout();
  await picker.click();
  await page.locator('.vehicle-panel').waitFor();
}
