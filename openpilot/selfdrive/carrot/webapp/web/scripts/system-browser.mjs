import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/system/labels.ts';

export function systemTrial() {
  const snapshot = {
    identity: {
      device_type: 'tici', imei: '000000123456789', dongle_id: 'deadcafe01234567',
      hardware_serial: 'SYSTEM-TEST-9876', position: null,
    },
    software: {
      version: '0.10.2', branch: 'system-trial', commit: 'acbd0123'.repeat(5),
      commit_date: '2026-01-01T00:00:00Z', last_update: '1767312000', model: 'Trial model',
    },
    connectivity: {
      ipv4: '192.0.2.42', sim_state: 'READY', modem_version: null,
      carrier: 'Trial mobile', technology: 'LTE', state: 'CONNECTED',
    },
    runtime: { uptime_seconds: 7380, memory_usage_percent: 43, free_space_percent: 68, cpu_temp_c: 51, state: 'live' },
    failed_fields: ['modem_version'],
  };
  return {
    features: ['system_status'], snapshot, reads: 0, unavailable: false,
    respond(route) {
      const request = route.request();
      assert.equal(request.method(), 'GET');
      assert.equal(new URL(request.url()).search, '');
      this.reads++;
      return this.unavailable ? route.fulfill({ status: 503 }) : route.fulfill({ json: snapshot });
    },
  };
}

export async function checkUnsupportedSystem(page) {
  const t = labels[await page.locator('html').getAttribute('lang')];
  await page.locator('main').getByText(t.unsupported).waitFor();
  assert.equal(await page.locator('.system-status-bar').count(), 0);
}

export async function checkSystem(page, base, trial, checkAccessibility) {
  const width = page.viewportSize().width;
  const url = base + '/system';
  const { identity, software, connectivity } = trial.snapshot;
  const privateFields = {
    imei: identity.imei, dongle_id: identity.dongle_id, hardware_serial: identity.hardware_serial, ipv4: connectivity.ipv4,
  };
  const checkPrivacy = text => {
    for (const [key, raw] of Object.entries(privateFields)) assert.ok(!text.includes(raw), key);
  };
  assert.equal(trial.reads, 0);
  trial.unavailable = width === 320;
  await page.goto(url);
  const t = labels[await page.locator('html').getAttribute('lang')];
  const main = page.locator('main');
  const bar = main.locator('.system-status-bar');
  const dialog = page.getByRole('dialog', { name: t.title });
  const row = field => dialog.locator('[data-field="' + field + '"]');
  const value = field => row(field).locator('.system-device-info__val').innerText();
  const checkLayout = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + width + '.png'),
    });
  };
  if (trial.unavailable) {
    await main.getByText(t.error).waitFor();
    assert.equal(await bar.count(), 0);
    trial.unavailable = false;
    await main.getByRole('button', { name: t.retry, exact: true }).click();
  }
  await bar.getByText(software.version).waitFor();
  await bar.getByText(software.model).waitFor();
  await bar.getByText(t.uptime(2, 3)).waitFor();
  assert.equal(trial.reads, width === 320 ? 2 : 1);
  checkPrivacy(await main.innerText());
  await checkLayout('system');
  await bar.press('Enter');
  await dialog.locator(':focus').waitFor();
  assert.equal(await value('branch'), software.branch);
  assert.equal(await value('carrier'), connectivity.carrier);
  assert.equal(await value('state'), t.live);
  assert.equal(await value('connectivity.state'), connectivity.state);
  assert.match(await value('memory_usage_percent'), /43/);
  assert.equal(await value('position'), t.missing);
  assert.equal(await value('modem_version'), t.failed);
  assert.ok(await row('position').isDisabled());
  assert.ok(await row('modem_version').isDisabled());
  await checkLayout('system-details');

  // Never write to the host clipboard, including on the permission-denied path.
  await page.evaluate(() => {
    Object.defineProperty(navigator, 'clipboard', {
      value: { writeText: async text => { window.trialCopy = text; } },
    });
  });
  for (const [key, raw] of Object.entries(privateFields)) {
    assert.equal(await value(key), raw);
    const button = dialog.getByRole('button', { name: t[key] + ' ' + raw, exact: true });
    assert.equal(await button.getAttribute('title'), t.copyRow(t[key], raw));
    await button.click();
    assert.equal(await page.evaluate(() => window.trialCopy), raw);
  }
  const copyAll = dialog.getByRole('button', { name: t.copyAll, exact: true });
  await copyAll.click();
  await dialog.getByRole('status').filter({ hasText: t.copied }).waitFor();
  const report = await page.evaluate(() => window.trialCopy);
  assert.ok(report.includes(software.branch) && report.includes(connectivity.carrier));
  for (const key of Object.keys(privateFields)) assert.ok(report.includes(t[key] + ': ••••'), key);
  checkPrivacy(report);
  if (width === 320) {
    await page.evaluate(() => {
      navigator.clipboard.writeText = async () => { throw new DOMException('Denied', 'NotAllowedError'); };
    });
    await copyAll.click();
    const manual = dialog.locator('.cw-manual-field textarea:focus');
    assert.equal(await manual.inputValue(), report);
    assert.ok(await manual.evaluate(el => el.readOnly && el.selectionStart === 0 && el.selectionEnd === el.value.length));
  }
  await page.goBack();
  await dialog.waitFor({ state: 'hidden' });
  await main.locator('.system-status-bar:focus').waitFor();
  assert.equal(page.url(), url);
  checkPrivacy(await page.evaluate(() => JSON.stringify([history.state, localStorage, sessionStorage])));
  if (width === 320) {
    trial.snapshot.runtime = {
      uptime_seconds: null, memory_usage_percent: null, free_space_percent: null, cpu_temp_c: null, state: 'stale',
    };
    await page.reload();
    await bar.click();
    assert.equal(await value('state'), t.stale);
    assert.ok(await row('memory_usage_percent').isDisabled());
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
  }
  const reads = trial.reads;
  await main.locator('a[href="/system/device"]').click();
  await main.getByText('TEST-12345').waitFor();
  assert.equal(await bar.count(), 0);
  checkPrivacy(await main.textContent());
  assert.equal(trial.reads, reads);
}
