import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { playbackFixture } from './recording-browser.mjs';
import { checkDownloads, checkExcluded, servePreview } from './download-browser.mjs';
import { checkReadOnlyRecordings, checkRecordings, recordingFeatures } from './recordings-browser.mjs';
import { checkUploads } from './upload-browser.mjs';
import { checkTrip } from './trip-browser.mjs';
import { checkRecent } from './recent-browser.mjs';
import { checkAccessibility } from './accessibility.mjs';

const routes = Array.from({ length: 150 }, (_, i) => {
  const route = (150 - i).toString(16).padStart(8, '0') + '--c4ed939d0d';
  const start = 1797652800 - i * 86400;
  return { route, start, end: start + 43 * 60, count: 43, video: true, cover: route + '--0' };
});
const trip = routes[0];
const id = index => trip.route + '--' + index;
const segments = Array.from({ length: trip.count }, (_, index) => {
  const start = trip.start + index * 60;
  return { index, segment: id(index), start, end: start + 60, video: true };
});

export async function checkDashcam(page, base) {
  const width = page.viewportSize().width;
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/logs/';
  let mode = 'ready';
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features = ['capabilities', ...recordingFeatures, 'read_dashcam_routes', 'read_dashcam_segments',
      'read_dashcam_recent', 'dashcam_thumbnail', 'dashcam_preview', 'read_dashcam_sources', 'read_dashcam_file',
      'preview_dashcam_download', 'download_dashcam',
      'preview_log_upload', 'start_log_upload', 'read_log_upload', 'retry_log_upload', 'cancel_job'];
    if (mode === 'read-only') {
      data.supported_features = data.supported_features.filter(name =>
        !name.includes('upload') && !name.includes('thumbnail') && !['dashcam_preview', 'delete_screen_recording', 'cancel_job'].includes(name));
    } else data.supported_features.push('mark_dashcam_recent');
    return route.fulfill({ json: data });
  };
  const poster = await readFile(new URL('../apps/web/src/entities/logs/media/road-1.jpg', import.meta.url));
  const preview = Buffer.from('R0lGODlhAQABAIAAAAAAAP///ywAAAAAAQABAAACAUwAOw==', 'base64');
  const writes = [], pages = [];
  const playback = playbackFixture(page, id(0));
  let recent = { segment: id(2) };
  const respond = route => {
    const req = route.request();
    const { pathname, searchParams } = new URL(req.url());
    const path = pathname.slice('/api/v1/logs/'.length);
    if (path === 'recent' && req.method() === 'PATCH') {
      recent = req.postDataJSON();
      writes.push(recent);
      return route.fulfill({ json: recent });
    }
    assert.equal(req.method(), 'GET');
    if (path === 'routes/' + trip.route + '/download/preview') return servePreview(route, segments, searchParams);
    if (path.startsWith('segments/')) return playback.respond(route, path);
    if (path === 'recent') return route.fulfill({ json: recent });
    if (path === 'thumbnail/' + id(1)) return route.fulfill({ status: 404 });
    if (path.startsWith('thumbnail/')) return route.fulfill({ contentType: 'image/jpeg', body: poster });
    if (path.startsWith('preview/')) return route.fulfill({ contentType: 'image/gif', body: preview });
    const offset = Number(searchParams.get('offset'));
    const limit = Number(searchParams.get('limit'));
    assert.ok(Number.isInteger(limit) && limit > 0 && limit <= 100);
    const order = searchParams.get('order');
    let data = routes;
    if (path === 'routes') {
      if (mode === 'error') return route.fulfill({ status: 503 });
      if (mode === 'empty') data = [];
    } else {
      assert.equal(path, 'routes/' + trip.route + '/segments');
      assert.ok(order === 'asc' || order === 'desc');
      data = order === 'asc' ? segments : segments.toReversed();
    }
    if (!order || limit === 20) pages.push([order, offset]);
    return route.fulfill({ json: { revision: 'b01dcafe01234567', total: data.length, items: data.slice(offset, offset + limit) } });
  };
  await page.route(capabilities, features);
  await page.route(api + '**', respond);
  try {
    const logs = page.locator('.device-logs');
    const card = logs.locator('article[data-record="' + trip.route + '"]');
    const tile = index => card.locator('[data-segment="' + id(index) + '"]');
    const check = index => tile(index).getByRole('checkbox');
    const marked = index => card.locator('[data-mark="' + id(index) + '"] button[aria-pressed=true]');
    await checkRecordings(page, base);
    await page.goto(base + '/logs');
    const heading = logs.locator('h1');
    await heading.waitFor();
    assert.ok(await heading.evaluate(el => el.clientHeight <= Math.ceil(parseFloat(getComputedStyle(el).lineHeight)) + 1),
      'Logs title wraps when tools and the recording switcher are available');
    await card.locator('button.logs-card__toggle').press('Enter');
    await marked(2).waitFor();
    await check(0).press('Space');
    assert.ok(await check(0).isChecked());
    await card.locator('[data-mark="' + id(0) + '"] button').click();
    await marked(0).waitFor();
    assert.deepEqual(writes, [{ segment: id(0) }]);
    await marked(2).waitFor({ state: 'detached' });
    await tile(0).locator('img[data-thumb]').evaluate(img => img.decode());
    await tile(1).scrollIntoViewIfNeeded();
    await tile(1).locator('[data-no-thumb]').waitFor();
    await page.mouse.move(0, 0);
    if (width === 1280) {
      await tile(0).hover();
      const gif = tile(0).locator('img[data-preview]');
      await gif.evaluate(img => img.decode());
      await page.mouse.move(0, 0);
      await gif.waitFor({ state: 'detached' });
    }
    await card.evaluate(el => el.scrollIntoView({ block: 'start' }));
    await checkAccessibility(page);
    assert.ok(await page.evaluate(() => [document.documentElement, ...document.querySelectorAll('.device-logs, .logs-segment-list')]
      .every(el => el.scrollWidth <= el.clientWidth + 1)), 'dashcam horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'dashcam-' + width + '.png'), animations: 'disabled',
    });
    await checkDownloads(page, card, check, trip.route);
    if (width === 320 || width === 1280) {
      await checkTrip(page, api, card, segments);
      assert.deepEqual(writes, [{ segment: id(0) }], 'trip summary playback changed the recent segment');
    }
    if (width === 320 || width === 844 || width === 1280) {
      await checkRecent(page, api, { segments, tile, marked, writes });
      await playback.test(tile(0));
    }
    await checkUploads(page, api, card, check, trip.route);
    if (width === 844) {
      mode = 'read-only';
      recent = { segment: id(2) };
      const before = writes.length;
      await page.reload();
      await card.locator('button.logs-card__toggle').click();
      await card.locator('[data-segment="' + id(2) + '"][data-recent=true]').waitFor();
      assert.equal(await card.locator('[data-mark]').count(), 0);
      assert.equal(await card.locator('img, .logs-selection__upload').count(), 0);
      await check(0).press('Space');
      assert.ok(await card.locator('.logs-selection__download').isEnabled());
      await tile(0).locator('button.logs-segment-tile__main').click();
      await page.waitForFunction(() => document.querySelector('dialog.device-logs__player video')?.readyState >= 2);
      await page.keyboard.press('Escape');
      await page.locator('dialog.device-logs__player').waitFor({ state: 'detached' });
      assert.equal(writes.length, before, 'read-only playback must not mark recent');
      await checkReadOnlyRecordings(page, base);
    }
    if (width !== 320) return;

    const list = card.locator('.logs-segment-list');
    assert.equal(await tile(20).count(), 0);
    await list.locator('.device-logs__status').evaluate(el => el.scrollIntoView({ block: 'end' }));
    await check(20).press('Space');
    assert.ok(await check(0).isChecked() && await check(20).isChecked());
    const all = card.locator('.logs-selection__all').getByRole('checkbox');
    assert.ok(await all.evaluate(el => el.indeterminate));
    await all.press('Space');
    assert.ok(await all.isChecked());
    assert.equal(await card.locator('.logs-selection__fraction').textContent(), '43 / 43');
    await card.locator('[data-order=asc] button').click();
    await tile(42).waitFor();
    assert.equal(await list.locator('[data-segment]').first().getAttribute('data-segment'), id(42));
    assert.ok(await check(42).isChecked(), 'select all includes unloaded segments after reverse sort');
    assert.deepEqual(pages.filter(([order]) => order), [['asc', 0], ['asc', 20], ['desc', 0]]);
    await checkExcluded(page, card, check, trip.route);
    await logs.locator('.logs-tools .cw-action-menu__trigger').click();
    await page.getByRole('menuitem', { name: /^(주행 목록 새로고침|Refresh drives|刷新行程列表)$/ }).click();
    await card.locator('button.logs-card__toggle').click();
    await tile(42).waitFor();
    assert.ok(await check(42).isChecked(), 'refresh preserves checks for a trip with the same revision');
    await card.locator('button.logs-card__toggle').click();
    await logs.locator('.logs-records + .device-logs__status').evaluate(el => el.scrollIntoView({ block: 'end' }));
    await logs.locator('article[data-record="' + routes[6].route + '"]').waitFor();
    assert.ok(pages.some(([order, offset]) => !order && offset === 6));

    mode = 'error';
    await page.reload();
    const retry = logs.locator('[data-error=routes] button');
    await retry.waitFor();
    mode = 'empty';
    await retry.click();
    await logs.locator('[data-empty=routes]').waitFor();
    assert.equal(await logs.locator('article[data-record]').count(), 0);
  } finally {
    await page.unroute(api + '**', respond);
    await page.unroute(capabilities, features);
  }
}
