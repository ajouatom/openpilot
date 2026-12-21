import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/vehicle/labels.ts';

const current = { name: 'Hyundai Ioniq 5 (with HDA II) 2022-24', platform: 'HYUNDAI_IONIQ_5' };
const target = { name: 'Kia EV6 (with HDA II) 2022-24', platform: 'KIA_EV6' };
const other = { name: 'Kia EV9 (MV)', platform: 'KIA_EV9' };
const unavailable = { name: 'Kia Forte 2019-21', platform: null };
const modelFirst = { name: 'CT6-2019 Advanced ACC', platform: 'CADILLAC_CT6_ACC' };

export function vehicleTrial() {
  const calls = [];
  const snapshot = {
    selected: current.name, fingerprint: current.platform, version: '0000000000000001',
    restart_required: false, vehicles: [current, target, other, unavailable, modelFirst],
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
      // A different client changed the pending selection after the last read.
      assert.deepEqual(request.postDataJSON(), { name: current.name, version: snapshot.version });
      Object.assign(snapshot, { selected: other.name, version: '0000000000000003' });
      return route.fulfill({ status: 409 });
    },
  };
}

export async function checkVehicle(page, base, trial, checkAccessibility) {
  const url = base + '/system/vehicle';
  assert.deepEqual(trial.calls, []);
  await page.goto(url);
  const panel = page.locator('.vehicle-panel');
  await panel.waitFor();
  const t = labels[await page.locator('html').getAttribute('lang')];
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

  await choice.click();
  await action(t.save).waitFor();
  await checkLayout();
  await action(t.save).click();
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

  if (page.viewportSize().width === 320) {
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
  await page.goto(base + '/intro');
  await page.getByText(trial.snapshot.selected, { exact: true }).waitFor();
  const picker = page.locator('main a[href="/system/vehicle?from=intro"]');
  await picker.click();
  await selection(trial.snapshot.selected === target.name ? target : other, true);
  await page.locator('main .cw-page-back[href="/intro"]').click();
  await page.getByText(trial.snapshot.selected, { exact: true }).waitFor();
  await checkLayout();
  await picker.click();
  await page.locator('.vehicle-panel').waitFor();
}
