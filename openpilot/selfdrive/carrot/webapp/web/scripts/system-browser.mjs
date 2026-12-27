import assert from 'node:assert/strict';
import { EventEmitter, once } from 'node:events';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/system/labels.ts';
import { labels as updates } from '../apps/web/src/device/update/labels.ts';

export function systemTrial() {
  const snapshot = {
    identity: {
      device_type: 'tici', imei: '000000123456789', dongle_id: 'deadcafe01234567',
      hardware_serial: 'SYSTEM-TEST-9876', position: null,
    },
    software: {
      version: '0.10.2', branch: 'system-trial', commit: 'acbd0123'.repeat(5),
      commit_date: "'1767225600 2026-01-01 09:00:00 +0900'", last_update: '1767312000', model: 'Trial model',
    },
    connectivity: {
      ipv4: '192.0.2.42', sim_state: 'READY', modem_version: null,
      carrier: 'Trial mobile', technology: 'LTE', state: 'CONNECTED',
    },
    runtime: {
      uptime_seconds: 7380, boot_time: 1767315600,
      memory_usage_percent: 43, free_space_percent: 68, cpu_temp_c: 51, state: 'live',
    },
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

function localBootTime(page, snapshot) {
  return page.evaluate(seconds => new Date(seconds * 1000).toLocaleString(document.documentElement.lang, {
    dateStyle: 'medium', timeStyle: 'short',
  }), snapshot.runtime.boot_time);
}

async function checkLiveSystem(context, base, snapshot) {
  // Keep the WebSocket route and the delayed HTTP response local to this page.
  const page = await context.newPage();
  page.setDefaultTimeout(8000);
  const delayed = Promise.withResolvers();
  try {
    const caps = await (await page.request.get(base + '/api/v1/capabilities')).json();
    await page.route('**/api/v1/capabilities', route => route.fulfill({
      json: { ...caps, supported_features: ['capabilities', 'system_status', 'stream'] },
    }));
    let reads = 0;
    await page.route('**/api/v1/system/status', async route => {
      if (++reads === 1) return route.fulfill({ json: snapshot });
      await delayed.promise;
      await route.fulfill({ json: { ...snapshot, software: { ...snapshot.software, branch: 'refreshed' } } });
    });
    const events = new EventEmitter();
    const nextSocket = () => once(events, 'connected', { signal: AbortSignal.timeout(8000) });
    let connections = 0;
    await page.routeWebSocket(url => url.pathname === '/api/v1/stream', socket => {
      assert.equal(new URL(socket.url()).search, '?topics=deviceState');
      const stream_epoch = 'test-' + ++connections;
      const send = frame => socket.send(JSON.stringify({ stream_epoch, ...frame }));
      send({ kind: 'hello', protocol_version: caps.protocol_version, server_build_id: caps.server_build_id,
        supported_features: ['deviceState'] });
      events.emit('connected', socket, send);
    });
    const sample = memoryUsagePercent => ({
      topic: 'deviceState', source_monotonic_time: String(memoryUsagePercent * 1e6), received_monotonic_ms: memoryUsagePercent,
      age_ms: 0, ttl_ms: 5000, valid: true, stale: false,
      payload: { memoryUsagePercent, freeSpacePercent: 101, cpuTempC: [null, 52.5, 47], deviceType: 'other', started: true },
    });
    const first = nextSocket();
    await page.goto(base + '/system?panel=info');
    const [socket, send] = await first;
    const t = labels[await page.locator('html').getAttribute('lang')];
    const field = id => page.locator('[data-field="' + id + '"]');
    const expect = (id, text) => field(id).getByText(text, { exact: true }).waitFor();
    send({ kind: 'snapshot', seq: 0, cursor: 0, jobs: null, states: [sample(62)] });
    await expect('memory_usage_percent', '62%');
    const bootTime = await localBootTime(page, snapshot);
    await expect('boot_time', bootTime);
    await expect('cpu_temp_c', '52.5 °C');
    assert.ok(await field('free_space_percent').isDisabled());

    // A visible-tab refresh must neither duplicate the socket nor roll back newer data.
    const refreshing = page.waitForRequest('**/api/v1/system/status');
    await page.evaluate(() => document.dispatchEvent(new Event('visibilitychange')));
    await refreshing;
    send({ kind: 'state', seq: 1, states: [sample(73)] });
    await expect('memory_usage_percent', '73%');
    delayed.resolve();
    await expect('branch', 'refreshed');
    await expect('memory_usage_percent', '73%');
    assert.equal(connections, 1);

    const second = nextSocket();
    await socket.close();
    const [, resume] = await second;
    await expect('state', t.unavailable);
    await expect('boot_time', bootTime);
    assert.ok(await field('memory_usage_percent').isDisabled());
    resume({ kind: 'snapshot', seq: 0, cursor: 0, jobs: null, states: [sample(84)] });
    await expect('memory_usage_percent', '84%');
    resume({ kind: 'state', seq: 1, states: [] });
    await expect('state', t.unavailable);
    assert.ok(await field('cpu_temp_c').isDisabled());
    assert.equal(connections, 2);
  } finally {
    delayed.resolve();
    await page.close();
  }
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
  const earlier = trial.reads; // The vehicle picker opens over the same screen.
  trial.unavailable = width === 320;
  await page.goto(url);
  const lang = await page.locator('html').getAttribute('lang');
  const t = labels[lang];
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
  await bar.getByText(software.commit.slice(0, 9), { exact: true }).waitFor();
  await bar.getByText(software.model).waitFor();
  await bar.getByText(t.uptime(2, 3)).waitFor();
  // The date leaves no gap beside the shorter values. Narrower screens list them.
  const viewport = page.viewportSize();
  for (const size of width === 320 ? [360, 390, 430, 560] : [width]) {
    await page.setViewportSize({ ...viewport, width: size });
    const heights = await bar.locator('.system-status-value').evaluateAll(items => items.map(item => item.offsetHeight));
    assert.equal(new Set(heights).size, 1, 'status values at ' + size + 'px: ' + heights);
    if (size === 390) await checkLayout('system-phone');
  }
  await page.setViewportSize(viewport);
  // The commit tells its date only when touched, and does not open the details behind it.
  const commit = bar.locator('.cw-tooltip__trigger');
  const bubble = page.getByRole('tooltip');
  const day = await page.evaluate(lang => new Date(2026, 0, 1).toLocaleDateString(lang, { dateStyle: 'long' }) + ' 09:00:00', lang);
  assert.ok(!(await bar.innerText()).includes('2026'));
  await commit.click();
  assert.equal(await bubble.innerText(), day);
  assert.ok(await bubble.evaluate(el => {
    const { left, top, right } = el.getBoundingClientRect();
    return left >= 0 && top >= 0 && right <= innerWidth;
  }));
  await checkLayout('system-commit');
  await page.keyboard.press('Escape');
  await bubble.waitFor({ state: 'hidden' });
  await commit.and(page.locator(':focus')).waitFor();
  await commit.click();
  await main.locator('h1').click();
  await bubble.waitFor({ state: 'hidden' });
  assert.equal(page.url(), url);
  const bootTime = await localBootTime(page, trial.snapshot);
  assert.equal(await bar.getByText(bootTime).count(), 0);
  assert.equal(trial.reads - earlier, width === 320 ? 2 : 1);
  checkPrivacy(await main.innerText());
  const cards = main.locator('.system-card');
  assert.equal(await cards.count(), 3);
  const live = path => main.locator('a[href="/system/' + path + '"] .system-row__side');
  // Waiting commits take the place of the installed commit, as in the menu badge.
  await live('update').waitFor();
  const pending = await page.locator('nav [aria-description]:visible').evaluateAll(links => links.map(link => link.getAttribute('aria-description')));
  assert.equal(await live('update').innerText(), pending.length ? updates[lang].pendingUpdate : software.commit.slice(0, 9));
  // One of the readings failed, so the row must not claim the device is fine.
  await live('diagnostics').getByText(t.failedCount(1), { exact: true }).waitFor();
  assert.equal(await live('models').count(), 0, 'an unread accelerator stays blank');
  assert.equal(await page.locator('.app-gpu').count(), 0);
  const [top, next] = await cards.evaluateAll(items => items.slice(0, 2).map(item => item.getBoundingClientRect().top));
  assert.equal(top === next, width === 1280, 'cards share a row only on a wide screen');
  await checkLayout('system');
  const heading = await page.locator('main .cw-page-head__title').first().innerText();
  await bar.locator('.system-status-bar__open').press('Enter');
  await dialog.locator(':focus').waitFor();
  assert.equal(page.url(), url + '?panel=info');
  assert.equal(await page.locator('main .cw-page-head__title').first().innerText(), heading, 'device info must not rename the page behind it');
  assert.equal(await page.locator('.cw-page-back').count(), 0);
  assert.equal(await value('branch'), software.branch);
  assert.equal(await value('carrier'), connectivity.carrier);
  assert.equal(await row('boot_time').locator('.system-device-info__val').textContent(), bootTime);
  await row('state').getByText(t.live, { exact: true }).waitFor();
  assert.equal(await value('technology'), connectivity.technology);
  assert.equal(await value('commit'), software.commit.slice(0, 9));
  // The IMEI heads the list and stays out of the text people paste into chats.
  assert.equal(await dialog.locator('[data-field]').first().getAttribute('data-field'), 'imei');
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
  assert.ok(report.includes(t.boot_time + ': ' + bootTime));
  assert.ok(report.includes(t.imei + ': 0000••••••6789') && !report.includes(identity.imei));
  for (const key of ['dongle_id', 'hardware_serial', 'ipv4']) assert.ok(report.includes(t[key] + ': ' + privateFields[key]), key);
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
  await main.locator('.system-status-bar__open:focus').waitFor();
  assert.equal(page.url(), url);
  checkPrivacy(await page.evaluate(() => JSON.stringify([history.state, localStorage, sessionStorage])));
  if (width === 320) {
    await checkLiveSystem(page.context(), base, trial.snapshot);
    trial.snapshot.runtime = {
      uptime_seconds: null, memory_usage_percent: null, free_space_percent: null, cpu_temp_c: null, state: 'stale',
    };
    await page.reload();
    await bar.locator('.system-status-bar__open').click();
    await row('state').getByText(t.stale, { exact: true }).waitFor();
    assert.equal(await value('boot_time'), t.missing);
    assert.ok(await row('boot_time').isDisabled());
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
