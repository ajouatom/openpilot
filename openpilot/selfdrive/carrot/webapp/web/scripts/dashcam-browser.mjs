import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { playbackFixture, videos } from './recording-browser.mjs';
import { checkDownloads, checkExcluded, servePreview } from './download-browser.mjs';
import { checkReadOnlyRecordings, checkRecordingLink, checkRecordings, recordingFeatures } from './recordings-browser.mjs';
import { checkUploads } from './upload-browser.mjs';
import { checkTrip } from './trip-browser.mjs';
import { checkRecent } from './recent-browser.mjs';
import { checkAccessibility } from './accessibility.mjs';
import { labels } from '../apps/web/src/device/logs/labels.ts';

const routes = Array.from({ length: 150 }, (_, i) => {
  const route = (150 - i).toString(16).padStart(8, '0') + '--c4ed939d0d';
  const start = 1797652800 - i * 86400;
  return { route, start, end: start + 43 * 60, count: 43, video: true, cover: route + '--0' };
});
const wideWidth = 900;
const trip = routes[0];
const id = index => trip.route + '--' + index;
const segmentsOf = ({ route, start, count }) => Array.from({ length: count }, (_, index) => {
  const at = start + index * 60;
  return { index, segment: route + '--' + index, start: at, end: at + 60, video: true };
});
const segments = segmentsOf(trip);

export async function checkDashcam(page, base) {
  const width = page.viewportSize().width;
  const wide = width >= wideWidth;
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/logs/';
  let mode = 'ready';
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features = ['capabilities', ...recordingFeatures, 'read_dashcam_routes', 'read_dashcam_segments',
      'read_dashcam_recent', 'dashcam_thumbnail', 'dashcam_preview', 'read_dashcam_sources', 'read_dashcam_file',
      'preview_dashcam_download', 'download_dashcam',
      'preview_log_upload', 'start_log_upload', 'read_log_upload', 'retry_log_upload', 'cancel_job', 'list_jobs'];
    if (mode === 'read-only') {
      data.supported_features = data.supported_features.filter(name =>
        !name.includes('upload') && !name.includes('thumbnail') && !['dashcam_preview', 'delete_screen_recording', 'cancel_job'].includes(name));
    } else data.supported_features.push('mark_dashcam_recent');
    if (mode === 'convert') data.supported_features.push('dashcam_video');
    return route.fulfill({ json: data });
  };
  const poster = await readFile(new URL('../apps/web/src/entities/logs/media/road-1.jpg', import.meta.url));
  const writes = [], pages = [], frames = new Set();
  let peak = 0;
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
    if (path.startsWith('thumbnail/')) {
      frames.add(route);
      peak = Math.max(peak, frames.size);
      return new Promise(done => setTimeout(done, 20)).then(() => {
        frames.delete(route);
        return route.fulfill({ contentType: 'image/jpeg', body: poster });
      });
    }
    if (path.startsWith('preview/')) return route.fulfill({ contentType: 'video/mp4', body: videos().mp4 });
    const offset = Number(searchParams.get('offset'));
    const limit = Number(searchParams.get('limit'));
    assert.ok(Number.isInteger(limit) && limit > 0 && limit <= 100);
    const order = searchParams.get('order');
    assert.ok(order === 'asc' || order === 'desc');
    let data = order === 'asc' ? routes.toReversed() : routes;
    if (path === 'routes') {
      if (mode === 'error') return route.fulfill({ status: 503 });
      if (mode === 'empty') data = [];
    } else {
      const owner = routes.find(item => path === 'routes/' + item.route + '/segments');
      if (path.startsWith('routes/ffffffff--')) return route.fulfill({ status: 404 });
      assert.ok(owner, path);
      data = segmentsOf(owner);
      if (order === 'desc') data.reverse();
    }
    if (path === 'routes') pages.push(['routes', order, offset]);
    else if (path.includes(trip.route) && limit === 20) pages.push(['segments', order, offset]);
    return route.fulfill({ json: { revision: 'b01dcafe01234567', total: data.length, items: data.slice(offset, offset + limit) } });
  };
  const jobs = route => route.fulfill({ json: { jobs: [] } });
  await page.route(capabilities, features);
  await page.route(base + '/api/v1/jobs', jobs);
  await page.route(api + '**', respond);
  try {
    const logs = page.locator('.device-logs');
    const card = logs.locator('article[data-record="' + trip.route + '"]');
    const tile = index => card.locator('[data-segment="' + id(index) + '"]');
    const check = index => tile(index).getByRole('checkbox');
    const marked = index => card.locator('[data-segment="' + id(index) + '"][data-recent=true] .logs-recent');
    const toggle = card.locator('button.logs-card__toggle');
    // The template lists segments beside the picture where there is room, and behind a disclosure on phones.
    const open = () => wide ? tile(0).waitFor() : toggle.press('Enter');
    const command = async name => {
      await logs.locator('.logs-tools .cw-action-menu__trigger').click();
      await page.locator('[role=menuitem], [role=menuitemcheckbox]').filter({ hasText: name }).click();
    };
    // Files beyond the browser's own limit play and save through the device's container change.
    async function checkConversion() {
      mode = 'convert';
      await page.reload();
      await tile(0).waitFor();
      let broken = true;
      const sample = videos().mp4;
      const stream = route => {
        const [segment, kind] = new URL(route.request().url()).pathname.split('/').slice(-2);
        if (kind === 'sources') return route.fulfill({ json: { segment, index: Number(segment.split('--').at(-1)), files: [
          { kind: 'video', name: 'qcamera.ts', format: 'mpegts', size: 65 * 1024 * 1024 },
        ] } });
        assert.equal(kind, 'video');
        return broken ? route.fulfill({ status: 503 }) : route.fulfill({ contentType: 'video/mp4', body: sample });
      };
      await page.route(api + 'segments/**', stream);
      try {
        await tile(0).locator('button.logs-segment-tile__main').click();
        const player = page.locator('dialog.device-logs__player');
        const failure = player.locator('.log-player__failure');
        await failure.getByRole('alert').waitFor();
        assert.equal(await failure.getByRole('button').count(), 2, 'retry and skip');
        broken = false;
        await failure.getByRole('button').first().click();
        await page.waitForFunction(src => {
          const el = document.querySelector('dialog.device-logs__player video');
          return el?.currentSrc === src && el.readyState >= 2;
        }, api + 'segments/' + id(0) + '/video');
        const save = player.locator('a.log-player__save');
        assert.equal(await save.getAttribute('download'), id(0) + '.mp4');
        assert.equal(await save.evaluate(link => link.href), api + 'segments/' + id(0) + '/video');
        await player.locator('.log-player__menu .cw-action-menu__trigger').click();
        await page.getByRole('menuitemcheckbox', { name: /^(다음 구간 자동 재생|Autoplay next segment|自动播放下一段)$/ }).click();
        await player.locator('video').evaluate(el => { el.currentTime = el.duration; });
        await page.waitForFunction(src => document.querySelector('dialog.device-logs__player video')?.currentSrc === src,
          api + 'segments/' + id(1) + '/video');
        await page.keyboard.press('Escape');
        await player.waitFor({ state: 'detached' });
      } finally {
        await page.unroute(api + 'segments/**', stream);
      }
    }

    // The address alone opens the player, on a clip the list has not read, and says when the clip is gone.
    async function checkLinks() {
      const player = page.locator('dialog.device-logs__player');
      const closed = async () => {
        await player.waitFor({ state: 'detached' });
        assert.equal(new URL(page.url()).search, '');
      };
      for (const reload of [false, true]) {
        if (reload) await page.reload();
        else await page.goto(base + '/logs?video=' + id(42));
        await player.locator('.log-player__segments').getByText('43 / 43', { exact: true }).waitFor();
      }
      await page.keyboard.press('Escape');
      await closed();
      await card.waitFor();
      const { noPlayable } = labels[await page.locator('html').getAttribute('lang')];
      for (const gone of [trip.route + '--99', 'ffffffff--c4ed939d0d--0']) {
        await page.goto(base + '/logs?video=' + gone);
        await logs.getByText(noPlayable, { exact: true }).waitFor();
        assert.equal(await player.count(), 0);
      }
    }

    // Rows far from the viewport are released without moving the page, and return with their checks.
    async function checkWideList() {
      await check(3).press('Space');
      const height = (await card.boundingBox()).height;
      await page.evaluate(() => document.activeElement.blur());
      for (let i = 0; i < 3; i++) {
        await logs.locator('.logs-records + .device-logs__status').evaluate(el => el.scrollIntoView({ block: 'end' }));
        await logs.locator('article[data-record="' + routes[6 * (i + 1)].route + '"]').waitFor();
      }
      await tile(0).waitFor({ state: 'detached' });
      assert.ok(Math.abs((await card.boundingBox()).height - height) <= 1, 'released rows must keep their height');
      const mounted = await logs.locator('.logs-segment-tile[data-segment]').count();
      assert.ok(mounted < 24 * 20, 'rows of distant trips stay mounted');
      await card.scrollIntoViewIfNeeded();
      await tile(3).waitFor();
      assert.ok(await check(3).isChecked(), 'released rows keep their selection');
      // The picture plays the trip from its first clip.
      const cover = card.locator('a.logs-preview');
      assert.equal(await cover.getAttribute('href'), '/logs?video=' + id(0));
      await cover.click();
      const player = page.locator('dialog.device-logs__player');
      await player.locator('.log-player__segments').getByText('1 / ' + segments.length, { exact: true }).waitFor();
      await page.keyboard.press('Escape');
      await player.waitFor({ state: 'detached' });
    }

    await checkRecordings(page, base);
    if (width === 1280) await checkRecordingLink(page, base);
    // The chronological playback fixtures exercise an explicitly saved oldest-first preference.
    await page.evaluate(() => localStorage.setItem('cw-logs-segment-sort-v1', 'asc'));
    await page.goto(base + '/logs');
    const heading = logs.locator('h1');
    await heading.waitFor();
    assert.ok(await heading.evaluate(el => el.clientHeight <= Math.ceil(parseFloat(getComputedStyle(el).lineHeight)) + 1),
      'Logs title wraps when tools and the recording switcher are available');
    assert.equal(await toggle.isVisible(), !wide);
    if (!wide) assert.equal(await tile(0).count(), 0, 'a closed trip must not read its segments');
    await open();
    await marked(2).waitFor();
    // The opened list glides into view, which closes a menu opened meanwhile.
    await card.locator('.logs-segment-list').evaluate(async el => {
      // The glide starts only after the opening animation, so stillness before that proves nothing.
      await Promise.allSettled(el.closest('.logs-card').getAnimations({ subtree: true })
        .filter(animation => animation.effect.getComputedTiming().endTime !== Infinity).map(animation => animation.finished));
      for (let top, still = 0; still < 4;) {
        await new Promise(done => setTimeout(done, 120));
        still = top === (top = el.getBoundingClientRect().top) ? still + 1 : 0;
      }
    });
    await check(0).press('Space');
    assert.ok(await check(0).isChecked());
    const thumb = await tile(0).locator('.logs-segment-tile__thumb').boundingBox();
    assert.ok(thumb.width >= 96 && thumb.height >= 56, 'segment thumbnails must stay legible');
    await tile(0).locator('img[data-thumb]').evaluate(img => img.decode());
    await tile(1).scrollIntoViewIfNeeded();
    await tile(1).locator('[data-no-thumb]').waitFor();
    assert.ok(peak > 0 && peak <= 3, 'thumbnails must leave connections for lists and playback');
    await page.mouse.move(0, 0);
    if (width === 1280) {
      // Keyboard focus plays the preview too. Test the pointer on its own.
      await page.evaluate(() => document.activeElement.blur());
      await tile(0).hover();
      const clip = tile(0).locator('video[data-preview]');
      await clip.waitFor();
      await page.waitForFunction(() => document.querySelector('video[data-preview]')?.currentTime > 0.2);
      await page.mouse.move(0, 0);
      await clip.waitFor({ state: 'detached' });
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
      assert.deepEqual(writes, [{ segment: segments.at(-1).segment }], 'a trip event marks the clip it plays');
    }
    if (width === 320 || width === 844 || width === 1280) {
      await checkRecent(page, api, { trip, segments, tile, marked, writes });
      await playback.test(tile(0));
    }
    await checkUploads(page, api, card, check, trip.route);
    if (width === 844) {
      mode = 'read-only';
      recent = { segment: id(2) };
      const before = writes.length;
      await page.reload();
      await open();
      await card.locator('[data-segment="' + id(2) + '"][data-recent=true]').waitFor();
      await tile(0).locator('.cw-action-menu__trigger').click();
      assert.equal(await page.getByRole('menuitemcheckbox').count(), 0);
      await page.keyboard.press('Escape');
      assert.equal(await card.locator('img, .logs-selection__send').count(), 0);
      await check(0).press('Space');
      assert.ok(await card.locator('.logs-selection__download').isEnabled());
      await tile(0).locator('button.logs-segment-tile__main').click();
      await page.waitForFunction(() => document.querySelector('dialog.device-logs__player video')?.readyState >= 2);
      await page.keyboard.press('Escape');
      await page.locator('dialog.device-logs__player').waitFor({ state: 'detached' });
      assert.equal(writes.length, before, 'read-only playback must not mark recent');
      await checkReadOnlyRecordings(page, base);
    }
    if (wide) {
      await checkConversion();
      await checkWideList();
    }
    if (width === 1280) {
      await checkLinks();
      // The list still asks for pictures. Leave it before the fixture goes away.
      await page.goto(base + '/system');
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
    await command(/^(구간 최신순|Newest segment first|最新片段优先)$/);
    await tile(42).waitFor();
    assert.equal(await list.locator('[data-segment]').first().getAttribute('data-segment'), id(42));
    assert.ok(await check(42).isChecked(), 'select all includes unloaded segments after reverse sort');
    assert.deepEqual(pages.filter(([kind]) => kind === 'segments').map(([, ...page]) => page), [['asc', 0], ['asc', 20], ['desc', 0]]);
    await checkExcluded(page, card, check, trip.route);
    await toggle.click();
    assert.match(await toggle.innerText(), /43/, 'a closed trip still shows how much is selected');
    await logs.locator('.logs-records + .device-logs__status').evaluate(el => el.scrollIntoView({ block: 'end' }));
    await logs.locator('article[data-record="' + routes[6].route + '"]').waitFor();
    assert.ok(pages.some(([kind, order, offset]) => kind === 'routes' && order === 'desc' && offset === 6));
    await command(/^(오래된 순|Oldest first|最早优先)$/);
    await logs.locator('article[data-record="' + routes.at(-1).route + '"]').waitFor();
    assert.equal(new URL(page.url()).searchParams.get('sort'), 'oldest');
    await command(/^(최신순|Newest first|最新优先)$/);
    await card.waitFor();

    await checkLinks();
    await page.evaluate(() => localStorage.removeItem('cw-logs-segment-sort-v1'));
    const viewport = page.viewportSize();
    try {
      await page.setViewportSize({ width: 575, height: 1000 });
      await page.goto(base + '/logs');
      await open();
      await tile(42).waitFor();
      assert.equal(await list.locator('[data-segment]').first().getAttribute('data-segment'), id(42));
      const visible = await list.evaluate(el => Array.from(el.querySelectorAll('[data-segment]'))
        .filter(row => row.getBoundingClientRect().bottom <= el.getBoundingClientRect().bottom + 1).length);
      assert.equal(visible, 10, 'a tall phone should show ten full segments');
    } finally {
      await page.setViewportSize(viewport);
    }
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
    await page.unroute(base + '/api/v1/jobs', jobs);
    await page.unroute(capabilities, features);
  }
}
