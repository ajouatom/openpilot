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
  // The installed server saves the external choice, because it also hands it to the Jetlink app.
  const installed = base + '/api/egpu/model';
  const endpoint = url => url.href.startsWith(installed) || url.href === diagnostics || url.href === api || url.href === api + '/retry';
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
      choice('springbock-noo-v8', 'Springbock NOO v8', { noo: true, jetson_only: true }),
    ] },
    internal: { current: 'cd210', pending: 'cd210', options: [
      choice('cd210', 'CD210'), choice('popv2', 'POPv2'), choice('dtr6', 'DTR6'),
    ] },
    jetson_fresh: true, internal_failed: false, gpu,
    jetlink: {
      host: 'jetson', state: 'ready', severity: 'ok', stage: null, detail: null, usb_block: null, update: null,
      addresses: ['192.168.60.2'], temperature: 61.4, active: true, fresh: true,
    },
  };
  const known = (id, name, extra) => ({ id, name, noo: false, host_only: false, jetson_sha256: id.padEnd(64, '0'), ...extra });
  const library = {
    effective: 'springbock',
    models: [known('springbock', 'Springbock', { host_only: true }), known('flip-flop', 'Flip Flop'), known('light-speed', 'Light Speed')],
    internal_model: {
      models: [{ id: 'cd210', name: 'CD210', available: true }, { id: 'popv2', name: 'POPv2', available: true },
        { id: 'dtr6', name: 'DTR6', available: false }],
      last: { selected: 'cd210', running: 'cd210', error: null },
    },
    app_pick: { model: 'flip-flop', failed: false },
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
    if (request.url() === installed) return route.fulfill({ json: { ok: true, library, jetlink: null } });
    if (request.url() === installed + '/library') {
      assert.equal(request.method(), 'POST');
      const body = request.postDataJSON();
      writes.push(body);
      snapshot.external.pending = library.app_pick.model = body.model;
      library.app_pick.failed = false;
      return route.fulfill({ json: { ok: true, library } });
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
  await page.route(capabilities, features, { times: 6 });
  await page.route(endpoint, respond);
  try {
    await page.goto(url);
    await panel.waitFor();
    const t = labels[await page.locator('html').getAttribute('lang')];
    const confirm = page.locator('dialog[open]').getByRole('button', { name: t.confirm, exact: true });
    const group = kind => panel.locator('[data-kind="' + kind + '"]');
    const boots = async (kind, current, pending) => {
      await group(kind).locator('[data-boot=pending]').filter({ hasText: pending }).waitFor();
      await group(kind).locator('[data-boot=current]').filter({ hasText: current }).waitFor();
    };
    const external = id => group('external').locator('[data-model="' + id + '"]');
    await boots('external', 'Springbock', 'Flip Flop');
    // The caution follows the model in use or chosen next, without another confirmation.
    const caution = group('external').locator('[data-caution]');
    assert.equal(await caution.innerText(), 'Springbock · ' + t.watch);
    snapshot.external.pending = 'springbock-noo-v8';
    await page.reload();
    await boots('external', 'Springbock', 'Springbock NOO v8');
    assert.equal(await caution.innerText(), 'Springbock, Springbock NOO v8 · ' + t.watch);
    await shot('models-caution');
    Object.assign(snapshot.external, { current: 'light-speed', pending: 'flip-flop' });
    await page.reload();
    await boots('external', 'Light Speed', 'Flip Flop');
    assert.equal(await caution.count(), 0);
    snapshot.external.current = 'springbock';
    await page.reload();
    await boots('external', 'Springbock', 'Flip Flop');
    // Springbock is only partly downloaded.
    const local = group('external').getByRole('checkbox', { name: t.local });
    await local.press('Space');
    await external('springbock').waitFor({ state: 'detached' });
    assert.equal(await group('external').locator('[data-model]').count(), 3);
    await local.press('Space');
    // Details open in place and nothing is saved before the confirmation.
    const row = external('light-speed').locator('button[aria-expanded]');
    await row.click();
    const use = external('light-speed').getByRole('button', { name: t.use, exact: true });
    await use.click();
    await confirm.waitFor();
    await page.keyboard.press('Escape');
    await confirm.waitFor({ state: 'hidden' });
    assert.equal(writes.length, 0);
    // The compare-and-set value must be the previous selection, even when it differs from this boot.
    await use.click();
    await confirm.click();
    await boots('external', 'Springbock', 'Light Speed');
    assert.equal(await row.getAttribute('aria-expanded'), 'true');
    assert.ok(await use.isDisabled());
    await group('external').locator('[data-pick]').getByText(t.appPick + ': Light Speed').waitFor();
    // A choice that did not reach the app can be sent again.
    library.app_pick.failed = true;
    await page.reload();
    await group('external').getByText(t.appPickFailed).waitFor();
    await row.click();
    await use.click();
    await confirm.click();
    await group('external').getByText(t.appPickFailed).waitFor({ state: 'detached' });
    const combobox = group('internal').getByRole('combobox');
    await combobox.click();
    assert.equal(await page.getByRole('option', { name: 'DTR6 (' + t.notInstalled + ')' }).getAttribute('aria-disabled'), 'true');
    await page.getByRole('option', { name: 'POPv2' }).click();
    await group('internal').locator('[data-last]').getByText(t.lastDrive + ': CD210 · POPv2 ' + t.internalNext).waitFor();
    await group('internal').getByText(t.internalSaved).waitFor();
    library.internal_model.last = { selected: 'popv2', running: 'cd210', error: 'no bundle' };
    await page.reload();
    await group('internal').getByText('POPv2 ' + t.internalFailed + ' (no bundle)').waitFor();
    await shot('models');
    await panel.getByRole('tab', { name: 'eGPU' }).click();
    await page.waitForURL(url + '?panel=gpu');
    await panel.locator('[data-jetlink=ok]').getByText(t.link.active, { exact: true }).waitFor();
    await panel.locator('[data-fact=address]').getByText('192.168.60.2').waitFor();
    assert.equal(await panel.getByRole('button', { name: t.report }).count(), 0);
    assert.equal(await panel.getByRole('progressbar').getAttribute('aria-valuenow'), '25');
    await shot('models-gpu');
    // The panel follows the device on its own: a recovery with its retry time, then a blocked model.
    Object.assign(gpu, { phase: 'ready', loading: false, downloaded_bytes: null, total_bytes: null,
      recovery: { state: 'waiting', reason: null, attempts: 2, limit: 5, retry_seconds: 40 } });
    Object.assign(snapshot.jetlink, { state: 'disconnected', severity: 'error', detail: 'no reply', active: false, fresh: false, temperature: null });
    await panel.getByText(t.states.recovering, { exact: true }).waitFor();
    await panel.getByText(t.attempts(2, 5)).waitFor();
    await panel.getByText(t.retryIn(40)).waitFor();
    await panel.locator('[data-jetlink=error]').getByText(t.link.disconnected, { exact: true }).waitFor();
    assert.equal(await panel.locator('[data-fact=temperature]').count(), 0);
    await shot('models-recovery');
    Object.assign(gpu, { phase: 'error', blocked: true, block: 'verify', recovery: null, retry_key: key });
    await panel.locator('[data-action=retry-model] button').waitFor();
    await panel.getByText(t.blocks.verify).waitFor();
    const download = panel.getByRole('button', { name: t.report });
    await download.click();
    await panel.getByText(t.noReport).waitFor();
    gpu.failure_phase = 'boot_validation';
    await panel.getByText(t.phases.boot_validation).waitFor();
    await shot('models-blocked');
    const [file] = await Promise.all([page.waitForEvent('download'), download.click()]);
    assert.equal(file.suggestedFilename(), 'egpu-diagnostics.json');
    assert.deepEqual(JSON.parse(await readFile(await file.path(), 'utf8')), report);
    await panel.locator('[data-action=retry-model] button').click();
    await page.locator('dialog[open] strong').getByText(gpu.model, { exact: true }).waitFor();
    await confirm.click();
    await panel.getByText(t.queued).waitFor();
    assert.equal(await panel.locator('[data-action=retry-model]').count(), 0);
    assert.deepEqual(writes, [
      { action: 'select', model: 'light-speed' },
      { action: 'select', model: 'light-speed' },
      { kind: 'internal', id: 'popv2', expected: 'cd210' },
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
