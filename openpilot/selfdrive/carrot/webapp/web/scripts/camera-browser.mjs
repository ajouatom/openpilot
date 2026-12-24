import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { checkAccessibility } from './accessibility.mjs';
import { cameraLabels } from '../apps/web/src/device/drive/camera-labels.ts';

export async function checkCamera(page, base) {
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/drive/diagnostics';
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features = ['capabilities', 'read_camera_status', 'control_camera_test',
      'create_camera_report', 'send_camera_report'];
    return route.fulfill({ json: data });
  };
  const id = '0123456789abcdef0123456789abcdef';
  const browser = { width: 0, height: 0, frames: 0, dropped: 0 };
  const actions = [], sends = [];
  let status = { phase: 'idle', camera: 'waiting', signaling: false, elapsed_s: 0, events: [] };
  let report;
  function record(phase, camera, elapsed_s) {
    const event = { phase, camera, elapsed_s, signaling: true };
    status = { ...event, events: [...status.events, event] };
  }
  const respond = route => {
    const req = route.request();
    if (req.method() === 'GET') {
      assert.equal(req.url(), api);
      if (status.phase === 'running' && status.camera === 'waiting') record('running', 'fresh', 2);
      return route.fulfill({ json: status });
    }
    assert.equal(req.method(), 'POST');
    const body = req.postDataJSON();
    if (req.url() === api) {
      actions.push(body);
      if (body.action === 'start') record('running', 'waiting', 0);
      else record('stopped', 'fresh', 3);
      return route.fulfill({ json: status });
    }
    if (req.url() === api + '/report') {
      assert.deepEqual(body, browser, 'no active video');
      report = { captured_at_ms: 1700000000000, status, browser };
      return route.fulfill({ json: { id, report } });
    }
    assert.equal(req.url(), api + '/send');
    sends.push(body);
    if (sends.length === 1) return route.fulfill({ status: 502 });
    return route.fulfill({ json: { sent: true } });
  };
  await page.route(capabilities, features);
  await page.route(api + '**', respond);
  try {
    await page.goto(base + '/drive');
    const t = cameraLabels[await page.locator('html').getAttribute('lang')];
    const dialog = page.getByRole('dialog', { name: t.title, exact: true });
    const button = name => dialog.getByRole('button', { name, exact: true });
    await page.getByRole('button', { name: t.title, exact: true }).press('Enter');
    await dialog.locator('[data-camera-phase=idle]').waitFor();
    await button(t.start).click();
    await dialog.locator('[data-camera-phase=running][data-camera-signal=fresh][data-camera-signaling=true]').waitFor();
    await button(t.stop).click();
    await dialog.locator('[data-camera-phase=stopped]').waitFor();
    await dialog.locator('details summary').click();
    assert.equal(await dialog.locator('.drive-camera__events li:visible').count(), status.events.length);
    await dialog.locator('details summary').click();
    assert.deepEqual(actions, [{ action: 'start' }, { action: 'stop' }]);
    assert.equal(await dialog.locator('.drive-camera__events li').count(), 3);
    assert.equal(report, undefined);
    await button(t.create).click();
    const preview = dialog.locator('.drive-camera__preview');
    assert.deepEqual(JSON.parse(await preview.textContent()), report);
    await checkAccessibility(page);
    assert.ok(await page.evaluate(() => [document.documentElement, document.querySelector('dialog[open] .cw-dialog__body')]
      .every(el => el.scrollWidth <= el.clientWidth + 1)));
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'camera-' + page.viewportSize().width + '.png'), animations: 'disabled',
    });
    const [download] = await Promise.all([page.waitForEvent('download'), button(t.download).click()]);
    assert.deepEqual(JSON.parse(await readFile(await download.path(), 'utf8')), report);
    assert.deepEqual(sends, [], 'preview and download must stay local');
    await button(t.send).click();
    await dialog.getByText(t.sendError, { exact: true }).waitFor();
    assert.deepEqual(sends, [{ id }]);
    await button(t.send).click();
    await dialog.getByText(t.sent, { exact: true }).waitFor();
    assert.deepEqual(sends, [{ id }, { id }]);
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
  } finally {
    await page.unroute(api + '**', respond);
    await page.unroute(capabilities, features);
  }
}
