import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/models/labels.ts';

function choice(id, name, extra) {
  return { id, name, noo: false, jetson_only: false, size: null, downloaded: true, partial_bytes: 0, jetson_bytes: null, ...extra };
}

export async function checkModels(page, base, checkAccessibility) {
  const url = base + '/system/models';
  const api = base + '/api/v1/system/models';
  const diagnostics = base + '/api/v1/diagnostics/egpu';
  const report = { model_id: 'springbock', sha256: 'f'.repeat(64), failure: { phase: 'load', error: 'failed to load' } };
  const endpoint = url => url.href === diagnostics || url.href === api || url.href === api + '/retry';
  const capabilities = base + '/api/v1/capabilities';
  const key = 'ab'.repeat(32);
  const gpu = {
    phase: 'downloading', model: 'Springbock', downloaded_bytes: 25000000, total_bytes: 100000000,
    blocked: false, retry_pending: false, retry_key: null, failure_phase: null, active: false, loading: true, seen: true,
  };
  const snapshot = {
    external: { current: 'springbock', pending: 'flip-flop', options: [
      choice('springbock', 'Springbock', { size: gpu.total_bytes, downloaded: false, partial_bytes: gpu.downloaded_bytes }),
      choice('flip-flop', 'Flip Flop', { size: 80000000, jetson_bytes: 80000000 }),
      choice('light-speed', 'Light Speed', { noo: true, size: 120000000 }),
    ] },
    internal: { current: 'standard', pending: 'standard', options: [
      choice('standard', 'Standard'), choice('nav', 'K-model Nav', { noo: true }),
    ] },
    jetson_fresh: true, internal_failed: false, gpu,
  };
  const writes = [];
  const features = async route => {
    const request = route.request();
    assert.equal(request.method(), 'GET');
    assert.ok(!(await request.headerValue('authorization')) && !(await request.headerValue('cookie')));
    const data = await (await route.fetch()).json();
    data.supported_features.push('get_models', 'select_model', 'retry_model', 'egpu_report');
    return route.fulfill({ json: data });
  };
  const respond = route => {
    const request = route.request();
    if (request.url() === diagnostics) {
      assert.equal(request.method(), 'GET');
      return gpu.failure_phase ? route.fulfill({ json: report }) : route.fulfill({ status: 404 });
    }
    if (request.url() === api + '/retry') {
      assert.equal(request.method(), 'POST');
      writes.push(request.postDataJSON());
      gpu.retry_pending = true;
    } else if (request.method() !== 'GET') {
      assert.equal(request.method(), 'PATCH');
      const body = request.postDataJSON();
      writes.push(body);
      snapshot[body.kind].pending = body.id;
    }
    return route.fulfill({ json: snapshot });
  };
  const panel = page.locator('.device-models');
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
    await page.goto(url);
    await panel.waitFor();
    const t = labels[await page.locator('html').getAttribute('lang')];
    const confirm = page.locator('dialog[open]').getByRole('button', { name: t.confirm, exact: true });
    const select = async (kind, id, current, pending) => {
      const group = panel.locator('[data-kind="' + kind + '"]');
      const option = group.locator('[data-model="' + id + '"]');
      await option.click();
      await confirm.click();
      await group.locator('[data-boot=pending]').filter({ hasText: pending }).waitFor();
      await group.locator('[data-boot=current]').filter({ hasText: current }).waitFor();
      assert.ok(await option.isDisabled());
    };
    // The compare-and-set value must be the previous selection, even when it differs from this boot.
    await select('external', 'light-speed', 'Springbock', 'Light Speed');
    await select('internal', 'nav', 'Standard', 'K-model Nav');
    await shot('models');
    await panel.locator('a[href="/system/models?panel=gpu"]').click();
    await page.waitForURL(url + '?panel=gpu');
    assert.equal(await panel.getByRole('progressbar').getAttribute('aria-valuenow'), '25');
    const download = panel.getByRole('button', { name: t.report });
    await download.click();
    await panel.getByText(t.noReport).waitFor();
    await shot('models-gpu');
    Object.assign(gpu, { phase: 'error', loading: false, blocked: true, retry_key: key, failure_phase: 'boot_validation',
      downloaded_bytes: null, total_bytes: null });
    await panel.locator('[data-action=refresh] button').click();
    await panel.locator('[data-action=retry-model] button').waitFor();
    const [file] = await Promise.all([page.waitForEvent('download'), download.click()]);
    assert.equal(file.suggestedFilename(), 'egpu-diagnostics.json');
    assert.deepEqual(JSON.parse(await readFile(await file.path(), 'utf8')), report);
    await panel.locator('[data-action=retry-model] button').click();
    await confirm.click();
    await panel.getByText(t.retrySaved).waitFor();
    assert.equal(await panel.locator('[data-action=retry-model] button:enabled').count(), 0);
    assert.deepEqual(writes, [
      { kind: 'external', id: 'light-speed', expected: 'flip-flop' },
      { kind: 'internal', id: 'nav', expected: 'standard' },
      { key },
    ]);
    // Reload the deep link with the packaged host's real capabilities and stop polling before teardown.
    await page.reload();
    await panel.getByText(t.unsupported).waitFor();
    assert.equal(await panel.getByRole('progressbar').count(), 0);
  } finally {
    await page.unroute(capabilities, features);
    await page.unroute(endpoint, respond);
  }
}
