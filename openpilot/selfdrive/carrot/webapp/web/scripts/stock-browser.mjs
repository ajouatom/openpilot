import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/stock/labels.ts';

const jsQR = createRequire(new URL('../apps/web/package.json', import.meta.url))('jsqr');
const device = '/api/v1/device/';
const version = '0000000000000001';

export function stockTrial() {
  const adb = { key: 'AdbEnabled', value: '0', version, writable: true, confirm: true };
  const ssh = { key: 'SshEnabled', value: '0', version, writable: true, confirm: false };
  const snapshot = {
    identity: { DeviceType: 'tici', DongleId: '0123456789abcdef', HardwareSerial: 'TEST-12345' },
    software: {
      Version: '0.10.1', GitBranch: 'trial-branch', GitCommit: 'abc123de'.repeat(5),
      UpdaterCurrentDescription: 'Trial build', UpdaterState: 'idle', UpdaterTargetBranch: 'trial-target',
      LastUpdateTime: '2026-01-01T00:00:00Z',
    },
    controls: [
      { key: 'LanguageSetting', value: 'en', version, writable: true, confirm: false },
      { key: 'IsMetric', value: '0', version, writable: false, confirm: false },
      { key: 'LongitudinalPersonality', value: '1', version, writable: true, confirm: false },
      adb, ssh,
    ],
    calibration: { status: 'calibrated', pitch: 1.2, yaw: -2.3 },
    guide_pages: 2,
  };
  const calls = [];
  return {
    features: ['get_stock_settings', 'update_stock_setting', 'get_stock_network', 'refresh_stock_network', 'get_guide_page', 'pair_device'],
    signal: 75,
    calls,
    nextGuide: {},
    saves: [],
    identity: snapshot.identity,
    async respond(route, path) {
      const request = route.request();
      const method = request.method();
      calls.push(method + ' ' + path.slice(device.length));
      if (method === 'PATCH') {
        assert.equal(path, device + 'settings');
        const { key, value, version: expected, confirmed } = request.postDataJSON();
        const control = key === adb.key ? adb : ssh;
        assert.equal(key, control.key);
        assert.equal(expected, control.version);
        assert.equal(confirmed, control.confirm && value === '1');
        this.saves.push([key, value]);
        if (this.hold) await this.hold;
        Object.assign(control, { value, version: String(this.saves.length + 1).padStart(16, '0'), confirm: false });
        return route.fulfill({ json: control });
      }
      if (path === device + 'network' && method === 'POST') {
        if (this.scanFails) return route.fulfill({ status: 503 });
        this.signal = 61;
      } else assert.equal(method, 'GET');
      if (path === device + 'settings') return route.fulfill({ json: snapshot });
      if (path === device + 'network') return route.fulfill({ json: {
        ipv4: '192.0.2.15', networks: [{ ssid: 'Test station', security: 'WPA2', signal: this.signal, connected: true }],
        sim_state: 'READY', hotspot: false, roaming: true, metered: null, apn: '',
      } });
      assert.match(path, /^\/api\/v1\/device\/guide\/[12]$/);
      assert.equal(request.resourceType(), 'fetch');
      const { hold, contentType = 'image/png' } = this.nextGuide;
      this.nextGuide = {};
      if (hold) await hold;
      const image = new URL('../../../../assets/training/step' + (Number(path.at(-1)) - 1) + '.png', import.meta.url);
      const body = await readFile(image);
      return route.fulfill({ body, contentType, headers: { 'content-length': String(body.length) } });
    },
  };
}

export async function checkStock(page, base, trial, checkAccessibility) {
  const url = base + '/system/device';
  assert.deepEqual(trial.calls, []);
  await page.goto(url);
  const panel = page.locator('.stock-panel');
  await panel.getByText('TEST-12345').waitFor();
  const t = labels[await page.locator('html').getAttribute('lang')];
  const category = panel.getByRole('combobox', { name: t.dvGroup });
  const group = async (name, key) => {
    await category.click();
    await page.getByRole('option', { name, exact: true }).click();
    await page.waitForURL(url + '?group=' + key);
  };
  const checkLayout = async () => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, page.url());
  };
  const dialog = page.getByRole('dialog');
  const action = name => dialog.getByRole('button', { name, exact: true });
  const guidePage = async number => {
    const image = dialog.getByRole('img', { name: t.dvImage.replace('{page}', number) });
    await image.evaluate(img => img.decode());
    assert.equal(trial.calls.at(-1), 'GET guide/' + number);
    assert.equal(await dialog.getByRole('alert').count(), 0);
  };
  const cancelNextPage = async leave => {
    const gate = Promise.withResolvers();
    trial.nextGuide = { hold: gate.promise };
    try {
      const [request] = await Promise.all([
        page.waitForRequest(base + device + 'guide/2'),
        action(t.dvNext).click(),
      ]);
      await dialog.getByText(t.loading, { exact: true }).waitFor();
      assert.equal(await dialog.getByRole('img').count(), 0);
      const [failed] = await Promise.all([
        // A later transport timeout must not count as a navigation cancellation.
        page.waitForEvent('requestfailed', { predicate: candidate => candidate === request, timeout: 2500 }),
        leave(),
      ]);
      assert.match(failed.failure().errorText, /ABORTED/);
    } finally {
      gate.resolve();
    }
  };
  assert.equal(await category.innerText(), t.dvDevice);
  const position = panel.locator('.system-row').filter({ hasText: t.DevicePosition });
  await position.getByText(t.unavailable, { exact: true }).waitFor();
  await checkLayout();
  assert.deepEqual(trial.calls, ['GET settings']);
  await panel.getByRole('button', { name: t.dvGuide }).click();
  await guidePage(1);
  assert.ok(await action(t.dvPrevious).isDisabled());
  await cancelNextPage(() => action(t.dvPrevious).click());
  await guidePage(1);
  trial.nextGuide = { contentType: 'text/plain' };
  await action(t.dvNext).click();
  await dialog.getByRole('alert').filter({ hasText: t.dvImageError }).waitFor();
  await action(t.retry).click();
  await guidePage(2);
  const content = dialog.getByRole('region', { name: t.dvGuide });
  await content.focus();
  assert.ok(await content.evaluate(el => document.activeElement === el));
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'guide-' + page.viewportSize().width + '.png'),
  });
  await action(t.dvPrevious).click();
  await guidePage(1);
  await cancelNextPage(() => page.keyboard.press('Escape'));
  await dialog.waitFor({ state: 'hidden' });
  await panel.getByRole('button', { name: t.dvCalibration }).click();
  await dialog.getByText(t.calibrated).waitFor();
  await dialog.getByText(t.pitch + ' 1.2°').waitFor();
  await dialog.getByText(t.yaw + ' -2.3°').waitFor();
  await action(t.close).click();
  await dialog.waitFor({ state: 'hidden' });
  const regulatory = panel.getByRole('button', { name: t.dvRegulatory, exact: true });
  await regulatory.press('Enter');
  const documentBody = dialog.getByRole('region', { name: t.dvRegulatory });
  const declaration = await readFile(new URL('../../../../assets/offroad/fcc.html', import.meta.url), 'utf8');
  const expected = await page.evaluate(html => {
    const doc = new DOMParser().parseFromString(html, 'text/html');
    return doc.body.textContent.replace(/\s+/g, ' ').trim();
  }, declaration);
  const article = documentBody.locator('article[lang="en"]');
  assert.ok(expected.length > 0);
  assert.equal((await article.innerText()).replace(/\s+/g, ' ').trim(), expected);
  assert.equal(await article.locator(':not(h3,h4,h5,p)').count(), 0);
  assert.ok(await documentBody.evaluate(el => el.scrollWidth <= el.clientWidth + 1));
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'regulatory-' + page.viewportSize().width + '.png'),
  });
  await documentBody.press('End');
  await page.waitForFunction(() => {
    const body = document.querySelector('dialog[open] [role=region]');
    return body && body.scrollTop + body.clientHeight >= body.scrollHeight - 1;
  });
  await page.goBack();
  await dialog.waitFor({ state: 'hidden' });
  assert.equal(page.url(), url);
  assert.ok(await regulatory.evaluate(el => el === document.activeElement));
  // Pairing follows the device's own screen. The camera needs a live reader.
  assert.ok(await panel.getByRole('button', { name: t.dvCamera, exact: true }).isDisabled());
  const pairing = base + '/api/v1/system/pairing';
  let answer;
  const pair = route => {
    assert.equal(route.request().method(), 'POST');
    return route.fulfill(answer);
  };
  await page.route(pairing, pair);
  const pairRow = panel.getByRole('button', { name: t.dvPair, exact: true });
  for (const [reply, text] of [
    [{ json: { state: 'disabled' } }, t.pairDisabled],
    [{ json: { state: 'paired' } }, t.pairPaired],
    [{ json: { state: 'unregistered' } }, t.pairUnregistered],
    [{ json: { state: 'ready', url: 'javascript:void 0' } }, t.pairError],
    [{ status: 503 }, t.pairError],
  ]) {
    answer = reply;
    await pairRow.click();
    await dialog.getByText(text, { exact: true }).waitFor();
    assert.equal(await dialog.getByRole('img').count(), 0);
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
  }
  // As long as a real RS256 token.
  const link = 'https://connect.comma.ai/?pair=' + ['h'.repeat(36), 'Pa-y_1'.repeat(24), 'sIg9'.repeat(85) + 'xy'].join('.');
  answer = { json: { state: 'ready', url: link } };
  await pairRow.click();
  const code = dialog.getByRole('img', { name: t.dvPair, exact: true });
  await code.evaluate(img => img.decode());
  assert.equal(await dialog.getByRole('link', { name: t.pairOpen, exact: true }).getAttribute('href'), link);
  const { data, width, height } = await code.evaluate(img => {
    const canvas = Object.assign(document.createElement('canvas'), { width: img.naturalWidth, height: img.naturalHeight });
    const ctx = canvas.getContext('2d');
    ctx.drawImage(img, 0, 0);
    const pixels = ctx.getImageData(0, 0, canvas.width, canvas.height);
    return { data: Array.from(pixels.data), width: pixels.width, height: pixels.height };
  });
  assert.equal(jsQR(Uint8ClampedArray.from(data), width, height)?.data, link);
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'pairing-' + page.viewportSize().width + '.png'),
  });
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await page.unroute(pairing, pair);
  assert.ok(!trial.calls.includes('GET network'));
  trial.identity.DeviceType = 'mici';
  await page.reload();
  await regulatory.click();
  await dialog.getByText(t.noDocument, { exact: true }).waitFor();
  assert.equal(await dialog.locator('article').count(), 0, 'the document belongs to another device');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await group(t.dvNetwork, 'network');
  await panel.getByText('Test station').waitFor();
  assert.match(await panel.innerText(), /192\.0\.2\.15/);
  assert.ok((await panel.innerText()).includes(t.dvReadOnly));
  await panel.getByText('(75%)').waitFor();
  await panel.getByText('READY', { exact: true }).waitFor();
  await panel.getByText(t.apnAuto, { exact: true }).waitFor();
  for (const [key, checked] of [['hotspot', 'false'], ['roaming', 'true']]) {
    const toggle = panel.getByRole('switch', { name: t[key], exact: true });
    assert.equal(await toggle.getAttribute('aria-checked'), checked);
    assert.ok(await toggle.isDisabled());
  }
  // An unread choice is not an off switch.
  assert.equal(await panel.getByRole('switch', { name: t.metered, exact: true }).count(), 0);
  await panel.locator('.system-row').filter({ hasText: t.metered }).getByText(t.unavailable, { exact: true }).waitFor();
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'network-' + page.viewportSize().width + '.png'),
  });
  const rescan = panel.getByRole('button', { name: t.rescan, exact: true });
  assert.ok(!trial.calls.includes('POST network'), 'opening the page must not start a scan');
  await rescan.click();
  await panel.getByText('(61%)').waitFor();
  trial.scanFails = true;
  await rescan.click();
  await panel.getByRole('status').filter({ hasText: t.rescanFailed }).waitFor();
  await panel.getByText('(61%)').waitFor();
  assert.equal(trial.calls.filter(call => call === 'POST network').length, 2);
  await group(t.dvToggles, 'toggles');
  const metric = panel.getByRole('switch', { name: t.dvIsMetric });
  assert.ok(await metric.isDisabled());
  assert.equal(await metric.getAttribute('aria-checked'), 'false');
  assert.equal(await panel.getByRole('combobox', { name: t.dvPersonality }).innerText(), t.dvStandard);
  await checkLayout();
  await group(t.dvSoftware, 'software');
  await panel.getByText('trial-branch').waitFor();
  assert.ok((await panel.innerText()).includes(t.dvReadOnly));
  assert.ok(!(await panel.innerText()).includes('2026-01-01T'), 'the update time uses the local format');
  await checkLayout();
  await group(t.dvDeveloper, 'developer');
  const adb = panel.getByRole('switch', { name: t.dvAdbEnabled });
  await adb.press('Space');
  await dialog.getByText(t.confirm.replace('{action}', t.dvAdbEnabled)).waitFor();
  await action(t.cancel).click();
  await dialog.waitFor({ state: 'hidden' });
  assert.equal(await adb.getAttribute('aria-checked'), 'false');
  assert.ok(!trial.calls.includes('PATCH settings'));
  await adb.click();
  await action(t.apply).waitFor();
  await checkLayout();
  await action(t.apply).click();
  await page.locator('.cw-toast[data-open=true]').filter({ hasText: t.done.replace('{action}', t.dvAdbEnabled) }).waitFor();
  assert.equal(await adb.getAttribute('aria-checked'), 'true');
  assert.deepEqual(trial.calls.slice(-2), ['PATCH settings', 'GET settings']);
  await page.reload();
  await adb.waitFor();
  assert.equal(await adb.getAttribute('aria-checked'), 'true');
  assert.deepEqual(trial.calls.slice(-3), ['PATCH settings', 'GET settings', 'GET settings']);
  assert.equal(trial.calls.filter(call => call === 'PATCH settings').length, 1);
  // A tap on another setting waits for the running save. A second tap on the same one is dropped.
  const ssh = panel.getByRole('switch', { name: t.dvSshEnabled });
  const gate = Promise.withResolvers();
  trial.hold = gate.promise;
  await adb.click();
  await adb.click();
  await ssh.click();
  assert.deepEqual(trial.saves.slice(1), [['AdbEnabled', '0']]);
  gate.resolve();
  await panel.locator('[role=switch][aria-checked=true]').and(ssh).waitFor();
  assert.equal(await adb.getAttribute('aria-checked'), 'false');
  assert.deepEqual(trial.saves.slice(1), [['AdbEnabled', '0'], ['SshEnabled', '1']]);
  await checkLayout();
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'stock-' + page.viewportSize().width + '.png'),
  });
}
