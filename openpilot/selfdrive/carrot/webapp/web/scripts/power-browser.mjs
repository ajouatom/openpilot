import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { stockTrial } from './stock-browser.mjs';
import { labels } from '../apps/web/src/device/power/labels.ts';

export async function checkPower(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const width = page.viewportSize().width;
  const stock = stockTrial();
  const device = base + '/api/v1/device/settings';
  const stockStatus = route => stock.respond(route, new URL(device).pathname);
  const home = base + '/system/danger';
  const capabilities = base + '/api/v1/capabilities';
  const models = base + '/api/v1/system/models';
  const api = base + '/api/v1/system/power/';
  const enabled = ['capabilities', width === 844 ? 'apply_power' : 'preview_power'];
  const features = async route => {
    const data = await (await route.fetch()).json();
    return route.fulfill({ json: { ...data, supported_features: enabled } });
  };
  const model = route => {
    assert.equal(route.request().method(), 'GET');
    const group = { current: 'standard', pending: 'standard', options: [] };
    return route.fulfill({ json: {
      external: group, internal: group, internal_failed: false, jetson_fresh: true,
      gpu: { model: 'Standard', phase: 'ready', seen: true, blocked: false, retry_pending: false },
    } });
  };
  let preview, receipt, pending;
  const calls = [];
  const respond = async route => {
    const request = route.request();
    assert.equal(request.method(), 'POST');
    const { action, ticket } = preview;
    if (request.url() === api + 'preview') {
      assert.deepEqual(request.postDataJSON(), { action });
      calls.push('preview');
      return route.fulfill({ json: preview });
    }
    assert.equal(request.url(), api + 'apply');
    assert.deepEqual(request.postDataJSON(), { action, ticket });
    calls.push('apply');
    if (pending) await pending.promise;
    return route.fulfill(receipt);
  };

  const button = action => page.locator('[data-power-action="' + action + '"] button');
  const dialog = page.locator('dialog[open]');
  const confirm = dialog.locator('.cw-dialog__foot button').last();
  const state = value => page.locator('[data-power-state="' + value + '"]').waitFor();
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('[data-power-action], dialog[open] .cw-dialog__body, dialog[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'power-' + name + '-' + width + '.png'), animations: 'disabled',
    });
  };
  let sequence = 0;
  const open = async (action, count, skipped = 0) => {
    preview = { action, count, skipped, ticket: (++sequence).toString(16).padStart(32, 'a') };
    receipt = undefined;
    await button(action).click();
    if (count) await confirm.and(page.locator(':enabled')).waitFor();
    else await state('empty');
    assert.deepEqual(calls.splice(0), ['preview']);
    assert.ok(!(await dialog.innerText()).includes(preview.ticket));
  };
  const result = async value => {
    await dialog.waitFor({ state: 'hidden' });
    await state(value);
    assert.deepEqual(calls.splice(0), ['apply']);
  };

  await page.route(capabilities, features);
  await page.route(api + '**', respond);
  await page.route(models, model);
  try {
    await page.goto(home);
    await state('unsupported');
    assert.equal(await page.locator('[data-power-action] button:enabled').count(), 0);
    enabled.push(width === 844 ? 'preview_power' : 'apply_power');
    await page.reload();
    await page.locator('[data-power-action="reboot"] button:enabled').waitFor();
    assert.deepEqual((await page.locator('[data-power-action]').evaluateAll(rows =>
      rows.map(row => row.dataset.powerAction))).sort(), [
      'delete_logs', 'delete_videos', 'reboot', 'rebuild_all', 'reset_camera_calibration', 'reset_settings', 'shutdown',
      'uninstall',
    ]);
    assert.deepEqual(calls, [], 'opening the page must not preview or apply an action');
    await inspect('actions');

    const { actions, irreversible, noGpu } = labels[await page.locator('html').getAttribute('lang')];
    async function reset(action, count, warning) {
      await open(action, count);
      const [title, , description] = actions[action];
      await dialog.getByText(title, { exact: true }).waitFor();
      await dialog.getByText(warning ? description + ' ' + warning : description, { exact: true }).waitFor();
      await dialog.locator('.cw-dialog__foot button').first().and(page.locator(':focus')).waitFor();
      await inspect(action);
      await page.goBack();
      await dialog.waitFor({ state: 'hidden' });
      assert.deepEqual(calls, [], 'Back must not execute a reset');
    }
    await reset('reset_camera_calibration', 2, irreversible);
    await reset('uninstall', 1, irreversible);
    enabled.push('get_stock_settings');
    await page.route(device, stockStatus);
    await page.goto(base + '/system/device');
    await button('reset_calibration').waitFor();
    assert.deepEqual(await page.locator('.stock-panel [data-power-action]').evaluateAll(rows =>
      rows.map(row => row.dataset.powerAction)), ['reboot', 'reset_calibration', 'shutdown']);
    assert.equal(await button('reset_camera_calibration').count(), 0);
    await reset('reset_calibration', 7);
    await page.goto(base + '/system/device?group=software');
    await open('uninstall', 1);
    await dialog.getByText(actions.uninstall[2], { exact: true }).waitFor();
    await inspect('uninstall-row');
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    assert.deepEqual(calls, [], 'Back must not remove anything');
    await page.goto(home);

    await open('delete_videos', 37, 2);
    await dialog.locator('[data-power-count="37"]').filter({ hasText: '37' }).waitFor();
    await dialog.locator('[data-power-skipped="2"]').filter({ hasText: '2' }).waitFor();
    assert.ok(await dialog.locator('.cw-dialog__foot button').first().evaluate(el => el === document.activeElement));
    await inspect('preview');
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    assert.equal(page.url(), home);
    assert.deepEqual(calls, [], 'Back must discard the ticket');

    await open('delete_videos', 36, 2);
    receipt = { status: 409 };
    pending = Promise.withResolvers();
    await Promise.all([page.waitForRequest(api + 'apply'), confirm.click()]);
    await state('pending');
    assert.ok(await button('delete_videos').isDisabled());
    pending.resolve();
    pending = undefined;
    await result('conflict');

    await open('delete_logs', 24, 3);
    receipt = { json: { action: 'delete_logs', count: 24, skipped: 3, applied: 19, requested: false } };
    await confirm.click();
    await result('incomplete');
    await page.locator('[data-power-applied="19"]').filter({ hasText: '19' }).waitFor();
    await page.locator('[data-power-count="24"]').filter({ hasText: '24' }).waitFor();
    await page.locator('[data-power-skipped="3"]').filter({ hasText: '3' }).waitFor();
    await inspect('partial');

    await open('reset_settings', 0, 1);
    assert.ok(await confirm.isDisabled());
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    assert.deepEqual(calls, []);

    await open('reboot', 1);
    receipt = { json: {} };
    await confirm.click();
    await result('unknown');
    assert.equal(await page.locator('[data-power-state="requested"], [data-power-state="complete"]').count(), 0);

    enabled.push('get_models');
    await page.goto(base + '/system/models?panel=gpu');
    await open('compile_restart', 2);
    receipt = { json: { action: 'compile_restart', count: 2, skipped: 0, applied: 2, requested: true } };
    await confirm.click();
    await result('requested');
    await inspect('gpu');
    await open('restart_gpu', 0);
    await dialog.getByText(noGpu, { exact: true }).waitFor();
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    await open('restart_gpu', 1);
    await dialog.getByText(actions.restart_gpu[2], { exact: true }).waitFor();
    await inspect('gpu-restart');
    receipt = { json: { action: 'restart_gpu', count: 1, skipped: 0, applied: 1, requested: true } };
    await confirm.click();
    await result('requested');
    await page.goto(home); // Stop model polling before removing the local handlers.
    assert.deepEqual(calls, [], 'no automatic replay');
  } finally {
    pending?.resolve();
    await page.unroute(device, stockStatus);
    await page.unroute(models, model);
    await page.unroute(api + '**', respond);
    await page.unroute(capabilities, features);
  }
}
