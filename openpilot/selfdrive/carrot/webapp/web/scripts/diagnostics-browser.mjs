import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';

const summary = 'Device summary\nMemory: 42%\n';
const capture = { ticket: 'ab'.repeat(16), target: 'https://example.org', content: '장치 [masked]\n' + 'x'.repeat(120) };

export async function checkDiagnostics(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const width = page.viewportSize().width;
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/diagnostics/';
  const enabled = ['capabilities'];
  const calls = [];
  const features = async route => {
    const data = await (await route.fetch()).json();
    return route.fulfill({ json: { ...data, supported_features: enabled } });
  };
  const zone = await page.evaluate(() => Intl.DateTimeFormat().resolvedOptions().timeZone);
  // Use the same instant on both sides even when the request crosses a second boundary.
  const clockEpoch = Math.floor(Date.now() / 1000) * 1000 + 999;
  let restoreClock;
  let saved;
  let synced = false, attempts = 0;
  const respond = async route => {
    const request = route.request();
    const action = request.method() + ' ' + request.url().slice(api.length);
    calls.push(action);
    switch (action) {
      case 'POST console':
        assert.deepEqual(request.postDataJSON(), { command: 'uptime' });
        return route.fulfill({ json: { content: 'uptime fixture <b>text</b>' } });
      case 'GET report':
        return route.fulfill({ json: { content: summary } });
      case 'POST tmux':
        assert.ok(!request.postData());
        return route.fulfill({ json: capture });
      case 'POST tmux/save':
      case 'POST tmux/send':
        assert.deepEqual(request.postDataJSON(), { ticket: capture.ticket });
        if (action === 'POST tmux/save') saved = capture.content;
        return route.fulfill({ json: { bytes: Buffer.byteLength(capture.content), sent: action.endsWith('/send') } });
      case 'GET tmux/download':
        if (!saved) return route.fulfill({ status: 404, json: {} });
        return route.fulfill({ contentType: 'application/octet-stream', body: Buffer.from(saved) });
      case 'GET clock':
      case 'POST clock': {
        const sync = action === 'POST clock';
        if (sync) {
          const body = request.postDataJSON();
          assert.deepEqual(body, { epoch_ms: clockEpoch, timezone: zone });
          synced = ++attempts === 2;
        }
        return route.fulfill({ json: {
          epoch_ms: clockEpoch + (synced ? 0 : 120000), threshold_sec: 10, timezone_changed: false,
          time_changed: sync && synced, failed_step: sync && !synced ? 'clock' : null,
        } });
      }
      default:
        assert.fail('unexpected diagnostic request ' + action);
    }
  };

  const home = '/system/diagnostics';
  const open = async focus => {
    await page.goto(base + home);
    if (focus === 'time-sync') {
      restoreClock = await page.evaluateHandle(epoch => {
        const original = Date.now;
        Date.now = () => epoch;
        return () => { Date.now = original; };
      }, clockEpoch);
    }
    await page.locator('main a[href="' + home + '?focus=' + focus + '"]').click();
    await page.locator('[data-diagnostic="' + focus + '"]').waitFor();
  };
  const panel = page.locator('[data-diagnostic]');
  const click = name => panel.locator('.diag-' + name).click();
  const reason = name => panel.locator('[data-reason="' + name + '"]').waitFor();
  const download = async (filename, content, trigger = () => click('download')) => {
    const [file] = await Promise.all([page.waitForEvent('download'), trigger()]);
    assert.equal(file.suggestedFilename(), filename);
    assert.equal(await readFile(await file.path(), 'utf8'), content);
  };
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('[data-diagnostic], .diag-confirm[open] .cw-dialog__body, .diag-confirm[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'diagnostics-' + name + '-' + width + '.png'), animations: 'disabled',
    });
  };

  await page.route(capabilities, features);
  await page.route(api + '**', respond);
  try {
    await open('system-console');
    await reason('unsupported');
    assert.deepEqual(calls, []);
    enabled.push('run_diagnostic', 'diagnostic_report', 'capture_tmux', 'save_tmux', 'download_tmux', 'send_tmux', 'read_clock', 'sync_clock');
    await page.reload();
    const command = panel.getByRole('combobox');
    for (const key of ['Enter', 'ArrowDown', 'Enter']) await command.press(key);
    await click('run');
    const log = panel.getByRole('log');
    await log.filter({ hasText: 'uptime fixture <b>text</b>' }).waitFor();
    await click('report');
    await panel.locator('.diag-report-preview').filter({ hasText: summary }).waitFor();
    await inspect('report');
    await download('carrot-diagnostics.txt', summary);
    await click('clear');
    await log.filter({ hasText: 'uptime fixture' }).waitFor({ state: 'hidden' });
    assert.deepEqual(calls.splice(0), ['POST console', 'GET report']);

    await open('tmux-capture');
    const savedButton = panel.getByRole('button', { name: /tmux\.log/ });
    await savedButton.press('Enter');
    await reason('noSavedLog');
    await inspect('tmux-missing');
    assert.deepEqual(calls.splice(0), ['GET tmux/download']);
    await click('capture');
    await panel.locator('.diag-preview').filter({ hasText: capture.content }).waitFor();
    await download('carrot-tmux.txt', capture.content);
    await inspect('tmux');
    await click('save');
    await reason('saved');
    await download('tmux.log', capture.content, () => savedButton.press('Enter'));
    await reason('downloadStarted');
    const dialog = page.locator('.diag-confirm');
    await click('send');
    await dialog.filter({ hasText: capture.target }).waitFor();
    await inspect('confirm');
    await dialog.locator('.diag-back').click();
    await dialog.waitFor({ state: 'hidden' });
    assert.deepEqual(calls, ['POST tmux', 'POST tmux/save', 'GET tmux/download'], 'cancel must not send');
    await click('send');
    await dialog.locator('.diag-submit').click();
    await reason('sent');
    assert.equal(await panel.locator('.diag-send:enabled').count(), 0);
    assert.deepEqual(calls.splice(0), ['POST tmux', 'POST tmux/save', 'GET tmux/download', 'POST tmux/send']);
    if (width === 320) {
      await page.goto(base + home + '?focus=tmux-send');
      await panel.locator('.diag-capture').waitFor();
      assert.deepEqual(calls, [], 'deep links must not capture or send automatically');
      await download('tmux.log', capture.content, () => savedButton.press('Enter'));
      assert.deepEqual(calls.splice(0), ['GET tmux/download']);
    }

    await open('time-sync');
    await panel.locator('.diag-zone').filter({ hasText: zone }).waitFor();
    await panel.locator('.diag-offset').filter({ hasText: /^\+\s*120(?!\d)/ }).waitFor();
    assert.deepEqual(calls, ['GET clock']);
    await click('sync');
    await reason('clockFailed');
    await inspect('clock');
    await click('sync');
    await reason('synced');
    await panel.locator('.diag-offset').filter({ hasText: /^0(?!\d)/ }).waitFor();
    assert.equal(attempts, 2);
  } finally {
    if (restoreClock) {
      await restoreClock.evaluate(restore => restore());
      await restoreClock.dispose();
    }
    await page.unroute(api + '**', respond);
    await page.unroute(capabilities, features);
  }
}
