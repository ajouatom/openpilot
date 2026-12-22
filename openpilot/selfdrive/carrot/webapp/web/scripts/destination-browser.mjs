import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { labels } from '../apps/web/src/device/destination/labels.ts';

const png = Buffer.from('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII=', 'base64');
const station = { latitude: 37.555, longitude: 126.971, place_name: 'Seoul Station' };
const system = '/navigation?from=system';

function destinationTrial(api, compact) {
  const state = { destination: null, invalid_destination: false, revision: '0000000000000001', key_configured: false, has_waypoints: compact };
  const late = Promise.withResolvers();
  const writes = [];
  const trial = {
    state, late, writes, readOnly: false, frames: 0, map: compact ? 'waiting' : 'ready',
    async features(route) {
      const data = await (await route.fetch()).json();
      data.supported_features.push('read_destination');
      if (!trial.readOnly) data.supported_features.push('save_destination', 'search_destination', 'navigation_preview');
      return route.fulfill({ json: data });
    },
    async respond(route) {
      const request = route.request();
      if (request.url() === api + 'destination') {
        if (request.method() === 'GET') return route.fulfill({ json: state });
        assert.equal(request.method(), 'PATCH');
        const destination = writes.length ? null : station;
        assert.deepEqual(request.postDataJSON(), { expected: state.revision, destination });
        writes.push(destination);
        Object.assign(state, { destination, has_waypoints: false, revision: String(writes.length + 1).padStart(16, '0') });
        return route.fulfill({ json: state });
      }
      if (request.url() === api + 'map.png') {
        assert.equal(request.method(), 'GET');
        trial.frames++;
        const headers = { 'X-Nav-Map-Status': trial.map };
        return route.fulfill(trial.map === 'ready'
          ? { headers, contentType: 'image/png', body: png }
          : { headers, status: 204 });
      }
      assert.equal(request.url(), api + 'search');
      assert.equal(request.method(), 'POST');
      const body = request.postDataJSON();
      const responses = {
        none: { status: 'ok', results: [] },
        offline: { status: 'offline', results: [] },
        old: { status: 'ok', results: [{ ...station, place_name: 'Obsolete result' }] },
        Seoul: { status: 'ok', results: [station] },
      };
      assert.deepEqual(Object.keys(body), ['query']);
      assert.ok(Object.hasOwn(responses, body.query));
      if (body.query === 'old') await late.promise;
      return route.fulfill({ json: responses[body.query] });
    },
  };
  return trial;
}

export async function checkDestination(page, base, checkAccessibility) {
  const width = page.viewportSize().width;
  const compact = width === 320;
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/navigation/';
  const trial = destinationTrial(api, compact);
  const picker = page.locator('.destination-picker');
  const input = picker.locator('.destination-search .cw-search-field__input');
  const submit = picker.locator('.destination-search .cw-btn[type=submit]');
  const result = picker.locator('.destination-result').filter({ hasText: station.place_name });
  const current = picker.locator('.destination-current').filter({ hasText: station.place_name });
  const message = text => picker.getByText(text, { exact: true }).waitFor();
  const search = async query => {
    await input.fill(query);
    await submit.click();
  };
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.destination-picker, .destination-results, dialog[open] .cw-dialog__body')]
      .every(el => el.scrollWidth <= el.clientWidth + 1)), name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + width + '.png'), animations: 'disabled',
    });
  };
  await page.route(capabilities, trial.features);
  await page.route(api + '**', trial.respond);
  try {
    await page.goto(base + system);
    assert.equal(await picker.locator('.destination-setup a').getAttribute('href'), '/system/diagnostics?focus=mapbox-token');
    const t = labels[await page.locator('html').getAttribute('lang')];
    await message(t.missing);
    assert.equal(await input.count(), 0);
    await page.locator('.cw-page-back[href="/system/diagnostics"]').click();
    await page.waitForURL(base + '/system/diagnostics');
    trial.state.key_configured = true;
    const [preview] = await Promise.all([
      page.waitForResponse(api + 'map.png'),
      page.locator('main a[href="' + system + '"]').click(),
    ]);
    assert.equal(preview.status(), compact ? 204 : 200);
    await page.waitForURL(base + system);
    await input.waitFor();
    assert.equal(await page.getByRole('dialog').count(), 0);
    const map = status => picker.locator('.destination-map[data-status="' + status + '"]');
    if (compact) {
      await map('waiting').getByText(t.waiting).waitFor();
      trial.map = 'position';
      await search('none');
      await message(t.empty);
      await search('offline');
      await message(t.offline);
      await map('position').getByText(t.position).waitFor();
      trial.map = 'ready';
      // Complete the obsolete request only after the replacement results are visible.
      const [old] = await Promise.all([page.waitForRequest(api + 'search'), search('old')]);
      const [failed] = await Promise.all([
        page.waitForEvent('requestfailed', { predicate: request => request === old, timeout: 2500 }),
        search('Seoul'),
      ]);
      assert.match(failed.failure().errorText, /ABORTED/);
    } else {
      await search('Seoul');
    }
    await result.waitFor();
    trial.late.resolve();
    await map('ready').locator('img').evaluate(img => img.decode());
    await inspect('destination-search');
    assert.equal(await picker.locator('.destination-result').count(), 1);
    if (compact) {
      trial.map = 'stale';
      await map('stale').getByText(t.stale).waitFor();
      assert.equal(await picker.locator('.destination-map img').count(), 0);
    }
    await result.click();
    if (compact) {
      await message(t.confirm);
      assert.deepEqual(trial.writes, []);
      await picker.getByRole('button', { name: t.proceed, exact: true }).click();
    }
    await message(t.saved);
    await current.waitFor();
    await page.goBack();
    await page.waitForURL(base + '/system/diagnostics');
    await picker.waitFor({ state: 'detached' });

    trial.map = 'position';
    await page.goto(base + '/drive');
    const expanded = page.locator('.drive-workspace[data-fullscreen=true]');
    await page.locator('.drive-fullscreen-toggle').press('Enter');
    await expanded.waitFor();
    const handle = page.locator('.drive-dock-wrap[data-collapsed=true] .drive-dock-handle');
    if (await handle.isVisible()) await handle.click();
    await page.locator('.drive-dock__btn--destination').click();
    await page.getByRole('dialog').locator('.destination-picker').waitFor();
    await current.waitFor();
    await map('position').getByText(t.position).waitFor();
    assert.equal(page.url(), base + '/drive');
    assert.equal(await expanded.count(), 1);
    await inspect('destination-drive');
    await picker.locator('.destination-cancel').click();
    await message(t.cancelled);
    assert.deepEqual(trial.writes, [station, null]);
    assert.equal(await current.count(), 0);
    if (compact) await page.goBack();
    else await page.keyboard.press('Escape');
    await picker.waitFor({ state: 'detached' });
    await expanded.waitFor();
    const frames = trial.frames;
    await page.goBack();
    await expanded.waitFor({ state: 'hidden' });
    await page.waitForURL(base + '/drive');
    if (compact) {
      await delay(1200); // More than one map refresh interval after dismissal.
      assert.equal(trial.frames, frames, 'closing the picker stops map requests');
      trial.state.invalid_destination = true;
      await page.goto(base + system);
      await message(t.corrupt);
      await picker.getByRole('button', { name: t.remove, exact: true }).click();
      await message(t.clearAll);
      await picker.getByRole('button', { name: t.keep, exact: true }).click();
      assert.deepEqual(trial.writes, [station, null]);
      trial.state.invalid_destination = false;
      trial.readOnly = true;
      trial.state.destination = station;
      await page.goto(base + system);
      await message(t.readOnly);
      await current.waitFor();
      assert.equal(await picker.locator('.destination-search, .destination-cancel').count(), 0);
    }
  } finally {
    trial.late.resolve();
    await page.unroute(capabilities, trial.features);
    await page.unroute(api + '**', trial.respond);
  }
}
