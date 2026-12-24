import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { overviewLabels } from '../apps/web/src/device/diagnostics/overview-labels.ts';
import { labels } from '../apps/web/src/device/diagnostics/labels.ts';

const summary = 'Device summary\nMemory: 42%\n';
const capture = { ticket: 'ab'.repeat(16), target: 'https://example.org', content: '장치 [masked]\n' + 'x'.repeat(120) };

// Row values come from the device. A failed read must not look like zero or disconnected.
async function checkOverview(page, base, home, enabled, inspect) {
  const t = overviewLabels[await page.locator('html').getAttribute('lang')];
  const remote = (address, connected) => ({ address, name: address, paired: true, connected, battery: null, config: null });
  const state = {
    bluetooth: { enabled: true, available: true, discovering: false, devices: [remote('A', true), remote('B', false)],
      pairing: null, prompt: null, failed: null, learning: null, button: null },
    'ssh-keys': { username: 'fixture', configured: true, key_count: 2, fingerprints: [], updated_at: null, revision: 'one' },
    'mapbox/tokens': { public: { configured: true, revision: 'p' }, secret: { configured: false, revision: 's' } },
    'navigation/destination': { revision: 'd', key_configured: true, invalid_destination: false, has_waypoints: false,
      destination: { latitude: 37.5, longitude: 127, place_name: 'Fixture place' } },
  };
  const paths = Object.keys(state);
  const match = url => url.origin === base && paths.some(path => url.pathname === '/api/v1/' + path);
  const respond = route => {
    assert.equal(route.request().method(), 'GET');
    const data = state[new URL(route.request().url()).pathname.slice('/api/v1/'.length)];
    return data ? route.fulfill({ json: data }) : route.fulfill({ status: 503, json: {} });
  };
  const link = path => page.locator('main .system-list a[href="' + path + '"]');
  const row = id => page.locator('[data-disclosure="' + id + '"]');
  const side = (target, text) => target.locator('.system-row__side').getByText(text, { exact: true }).waitFor();
  const bluetooth = link(home + '/bluetooth');
  enabled.push('bluetooth_status', 'read_ssh_keys', 'read_mapbox', 'read_destination');
  await page.route(match, respond);
  try {
    await page.goto(base + '/system');
    await page.locator('main a[href="' + home + '"]').click();
    await side(bluetooth, t.connected('1'));
    await side(row('ssh-keys'), t.keys('2'));
    await side(row('mapbox-token'), t.configured);
    await side(link(home + '/assistant'), t.unavailable);
    await link('/navigation?from=system').first().getByText('Fixture place', { exact: true }).waitFor();
    assert.equal(await page.locator('.device-connection').isVisible(), false);
    await inspect('overview');

    // Opening another row closes the first one and keeps a single Back step.
    const ssh = row('ssh-keys').locator('> button');
    await ssh.press('Enter');
    await page.waitForURL(base + home + '?focus=ssh-keys');
    await row('ssh-keys').locator('.device-ssh').waitFor();
    await ssh.and(page.locator(':focus')).waitFor();
    await row('mapbox-token').locator('> button').click();
    await row('mapbox-token').locator('a[href="/navigation?from=system"]').waitFor();
    assert.equal(await ssh.getAttribute('aria-expanded'), 'false');
    assert.equal(await page.locator('.diag-panel').count(), 1);
    await inspect('overview-open');
    await bluetooth.click();
    await page.waitForURL(base + home + '/bluetooth');
    await page.locator('.detail-header__meta').getByText(t.connected('1'), { exact: true }).waitFor();
    // The header leads to the plain list. The browser's own Back returns to the open row.
    await page.goBack();
    await page.waitForURL(base + home + '?focus=mapbox-token');
    await bluetooth.and(page.locator(':focus')).waitFor();
    await row('mapbox-token').locator('.diag-panel').waitFor();
    await row('mapbox-token').locator('> button').click();
    await page.waitForURL(base + home);
    assert.equal(await page.locator('.diag-panel').count(), 0);

    state.bluetooth = state['ssh-keys'] = undefined;
    state['mapbox/tokens'].public.configured = false;
    await side(bluetooth, t.unknown);
    await side(row('ssh-keys'), t.unknown);
    await side(row('mapbox-token'), t.missing);
    await page.locator('main .cw-page-back').click();
    await page.waitForURL(base + '/system');

    await page.goto(base + home + '?focus=time-sync');
    await row('time-sync').locator('> button:focus').waitFor();
    await page.locator('main .cw-page-back').click();
    await page.waitForURL(base + '/system');
  } finally {
    await page.unroute(match, respond);
  }
}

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
  let synced = false, attempts = 0, automatic = 0;
  const respond = async route => {
    const request = route.request();
    const action = request.method() + ' ' + request.url().slice(api.length);
    calls.push(action);
    switch (action) {
      case 'POST console':
        // A clean checkout answers the change list with an empty document.
        if (request.postDataJSON().command === 'git_diff') return route.fulfill({ json: { content: '' } });
        assert.deepEqual(request.postDataJSON(), { command: 'uptime' });
        return route.fulfill({ json: { content: 'uptime fixture <b>text</b>' } });
      case 'GET report':
        return route.fulfill({ json: { content: summary } });
      case 'POST tmux':
        assert.ok(!request.postData());
        return route.fulfill({ json: capture });
      case 'POST tmux/send':
        assert.deepEqual(request.postDataJSON(), { ticket: capture.ticket });
        return route.fulfill({ json: { bytes: Buffer.byteLength(capture.content), sent: true } });
      case 'GET clock':
      case 'POST clock': {
        const sync = action === 'POST clock';
        if (sync && !automatic) {
          // Each page load offers the browser time once. A failure must stay silent.
          automatic++;
          const { epoch_ms, timezone } = request.postDataJSON();
          assert.equal(timezone, zone);
          assert.ok(Math.abs(epoch_ms - Date.now()) < 60_000);
          return route.fulfill({ status: 503, json: {} });
        }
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

  const resetClock = async () => {
    await restoreClock?.evaluate(restore => restore());
    await restoreClock?.dispose();
    restoreClock = undefined;
  };

  const home = '/system/diagnostics';
  const open = async focus => {
    // The automatic check must not repeat when a panel opens.
    const offered = enabled.includes('sync_clock')
      && page.waitForResponse(r => r.url() === api + 'clock' && r.request().method() === 'POST');
    await page.goto(base + home);
    await offered;
    if (focus === 'time-sync') {
      restoreClock = await page.evaluateHandle(epoch => {
        const original = Date.now;
        Date.now = () => epoch;
        return () => { Date.now = original; };
      }, clockEpoch);
    }
    await page.locator('[data-disclosure="' + focus + '"] > button').click();
    await page.locator('[data-disclosure="' + focus + '"] .diag-panel').waitFor();
  };
  const panel = page.locator('.diag-panel');
  const reports = page.locator('.diag-report');
  const words = labels[await page.locator('html').getAttribute('lang')];
  // A confirmation repeats the action name, so the panel's own buttons exclude it.
  const button = name => panel.getByRole('button', { name: words[name], exact: true }).and(page.locator(':not(dialog *)'));
  const click = name => button(name).click();
  const reason = name => panel.locator('[data-reason="' + name + '"]').waitFor();
  const download = async (filename, content, trigger = () => click('download')) => {
    const [file] = await Promise.all([page.waitForEvent('download'), trigger()]);
    assert.equal(file.suggestedFilename(), filename);
    assert.equal(await readFile(await file.path(), 'utf8'), content);
  };
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.diag-panel, .diag-report, .system-list > li, dialog[open] .cw-dialog__body, dialog[open] .cw-dialog__foot')]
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
    enabled.push('run_diagnostic', 'diagnostic_report', 'capture_tmux', 'send_tmux');
    await page.reload();
    const command = panel.getByRole('combobox');
    const log = panel.getByRole('log');
    if (width === 320) {
      for (const key of ['Enter', 'ArrowDown', 'ArrowDown', 'ArrowDown', 'Enter']) await command.press(key);
      await click('run');
      await log.filter({ hasText: words.noChanges }).waitFor();
      for (const key of ['Enter', 'ArrowDown', 'Enter']) await command.press(key);
    } else for (const key of ['Enter', 'ArrowDown', 'ArrowDown', 'ArrowDown', 'ArrowDown', 'Enter']) await command.press(key);
    await click('run');
    await log.filter({ hasText: 'uptime fixture <b>text</b>' }).waitFor();
    await log.filter({ hasText: '$ uptime' }).waitFor();
    const saveReport = reports.getByRole('button', { name: words.saveReport, exact: true });
    await download('carrot-diagnostics.txt', summary, () => saveReport.click());
    assert.equal(await reports.locator('textarea').count(), 0, 'the text appears only when the file fails');
    await saveReport.and(page.locator(':focus')).waitFor();
    await inspect('report');
    // A browser that blocks the file still offers the text.
    await page.evaluate(() => {
      const create = URL.createObjectURL;
      URL.createObjectURL = () => { URL.createObjectURL = create; throw new Error('blocked'); };
    });
    await saveReport.click();
    await reports.getByRole('alert').getByText(words.downloadFailed).waitFor();
    assert.equal(await reports.locator('textarea').inputValue(), summary);
    await inspect('report-text');
    await click('clear');
    await log.filter({ hasText: 'uptime fixture' }).waitFor({ state: 'hidden' });
    assert.deepEqual(calls.splice(0), [...width === 320 ? ['POST console'] : [], 'POST console', 'GET report', 'GET report']);

    await open('tmux-capture');
    const preview = panel.getByRole('region', { name: words.preview });
    await preview.filter({ hasText: '[masked]' }).waitFor();
    await download('carrot-tmux.txt', capture.content);
    await inspect('tmux');
    await click('recapture');
    await reason('ready');
    assert.equal(await button('send').count(), 0);
    assert.deepEqual(calls.splice(0), ['POST tmux', 'POST tmux']);

    await open('tmux-send');
    await preview.filter({ hasText: '[masked]' }).waitFor();
    await download('carrot-tmux.txt', capture.content);
    const dialog = page.getByRole('dialog', { name: words.sendTitle, exact: true });
    await click('send');
    await dialog.filter({ hasText: capture.target }).waitFor();
    await inspect('confirm');
    await dialog.getByRole('button', { name: words.cancel, exact: true }).click();
    await dialog.waitFor({ state: 'hidden' });
    await button('send').and(page.locator(':focus')).waitFor();
    assert.deepEqual(calls, ['POST tmux'], 'cancel must not send');
    await click('send');
    await dialog.getByRole('button', { name: words.send, exact: true }).click();
    await reason('sent');
    assert.deepEqual(calls.splice(0), ['POST tmux', 'POST tmux/send']);
    // A ticket sends one log once. Another send reviews a new capture first.
    await click('send');
    await dialog.waitFor();
    assert.deepEqual(calls.splice(0), ['POST tmux']);
    await page.keyboard.press('Escape');
    if (width === 320) {
      await page.goto(base + home + '?focus=tmux-send');
      await preview.filter({ hasText: '[masked]' }).waitFor();
      assert.deepEqual(calls.splice(0), ['POST tmux'], 'deep links must not send automatically');
    }

    enabled.push('read_clock', 'sync_clock');
    await open('time-sync');
    await panel.getByText(words.offset('120'), { exact: true }).waitFor();
    assert.deepEqual(calls, ['POST clock', 'GET clock']);
    await click('sync');
    await reason('clockFailed');
    await inspect('clock');
    await click('sync');
    await reason('synced');
    await panel.getByText(words.offset('0'), { exact: true }).waitFor();
    assert.equal(attempts, 2);
    enabled.splice(enabled.indexOf('sync_clock'), 1);
    await resetClock();
    await checkOverview(page, base, home, enabled, inspect);
  } finally {
    await resetClock();
    await page.unroute(api + '**', respond);
    await page.unroute(capabilities, features);
  }
}
