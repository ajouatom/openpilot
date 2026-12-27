import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { checkAccessibility } from './accessibility.mjs';
import { videos } from './recording-browser.mjs';

export const recordingFeatures = [
  'read_screen_recordings', 'read_screen_recording_info', 'screen_recording_thumbnail',
  'play_screen_recording', 'download_screen_recording', 'delete_screen_recording',
];

const finished = {
  id: 'a1'.repeat(16), name: '20261219-075500.mp4', ext: 'mp4', modified: 1797652800,
  size: 321642, active: false, duration_ms: 42000,
};
const active = {
  id: 'b2'.repeat(16), name: '20261219-080000.mp4', ext: 'mp4', modified: 1797653100,
  size: 65536, active: true,
};

// Device preview without FFmpeg, upload or deletion. A missing recording
// directory is an empty list; a newly finished TS file is playable after a reload.
export async function checkReadOnlyRecordings(page, base) {
  const path = '/api/v1/logs/recordings';
  const pattern = base + path + '**';
  const body = videos().mpegts;
  const clip = { ...finished, name: 'clip.ts', ext: 'ts', size: body.length, duration_ms: undefined };
  const file = path + '/' + clip.id;
  const items = [];
  const respond = route => {
    const request = route.request();
    assert.equal(request.method(), 'GET');
    const { pathname } = new URL(request.url());
    if (pathname === path) return route.fulfill({ json: { revision: 'read-only', total: items.length, items } });
    assert.equal(pathname, file + '/video');
    return route.fulfill({ contentType: 'video/mp2t', body, headers: { 'content-length': String(body.length) } });
  };
  await page.route(pattern, respond);
  try {
    await page.locator('[data-filter=recordings] button').last().click();
    await page.locator('[data-empty=recordings]').waitFor();
    items.push(clip);
    await page.reload();
    const row = page.locator('article.logs-card--screen[data-record="' + clip.id + '"]');
    await row.waitFor();
    assert.equal(await row.locator('img').count(), 0);
    assert.equal(await row.locator('a[download]').evaluate(link => link.href), base + file + '/download');
    await row.locator('button[aria-haspopup=menu]').click();
    assert.equal(await page.getByRole('menuitem').count(), 1);
    await page.keyboard.press('Escape');
    await row.locator('button.logs-screen-card__thumb').click();
    await page.waitForFunction(() => document.querySelector('dialog.log-player video')?.readyState >= 2);
    const player = page.locator('dialog.log-player');
    assert.ok(await player.locator('video').evaluate(el => el.src.startsWith('blob:') || !!el.canPlayType('video/mp2t')));
    assert.equal(await player.locator('a[download]').getAttribute('download'), clip.name);
    await page.keyboard.press('Escape');
    await player.waitFor({ state: 'detached' });
  } finally {
    await page.unroute(pattern, respond);
  }
}

// A link to a recording that the first page does not hold still opens it.
export async function checkRecordingLink(page, base) {
  const path = '/api/v1/logs/recordings';
  const pattern = base + path + '**';
  const body = videos().mp4;
  const items = Array.from({ length: 90 }, (_, index) => ({
    ...finished, id: index.toString(16).padStart(32, '0'), name: index + '.mp4', modified: finished.modified - index,
  }));
  const offsets = [];
  const respond = route => {
    const { pathname, searchParams } = new URL(route.request().url());
    if (pathname !== path) return route.fulfill(pathname.endsWith('/video') ? { contentType: 'video/mp4', body } : { status: 404 });
    const offset = Number(searchParams.get('offset')), limit = Number(searchParams.get('limit'));
    offsets.push(offset);
    return route.fulfill({ json: { revision: 'linked', total: items.length, items: items.slice(offset, offset + limit) } });
  };
  await page.route(pattern, respond);
  try {
    await page.goto(base + '/logs?filter=screen&video=' + items.at(-1).id);
    const player = page.locator('dialog.log-player');
    await player.getByText('89.mp4', { exact: true }).first().waitFor();
    assert.deepEqual(offsets, [0, 80]);
    await page.keyboard.press('Escape');
    await player.waitFor({ state: 'detached' });
    assert.equal(new URL(page.url()).search, '?filter=screen');
    await page.goto(base + '/logs?filter=screen&video=' + 'f'.repeat(32));
    await page.locator('.logs-empty').waitFor();
    assert.equal(await player.count(), 0);
  } finally {
    await page.unroute(pattern, respond);
  }
}

export async function checkRecordings(page, base) {
  const width = page.viewportSize().width;
  const path = '/api/v1/logs/recordings';
  const file = path + '/' + finished.id;
  const pattern = url => url.origin === base && (url.pathname === path || url.pathname.startsWith(path + '/'));
  const media = name => readFile(new URL('../apps/web/src/entities/logs/media/graphs.' + name, import.meta.url));
  const [poster, video] = await Promise.all([media('png'), media('mp4')]);
  const pending = Promise.withResolvers();
  const deletes = [];
  let items = [active, finished];
  let videos = 0, infos = 0;
  const respond = async route => {
    const request = route.request();
    const { pathname, searchParams } = new URL(request.url());
    if (request.method() === 'DELETE') {
      deletes.push(pathname);
      assert.equal(pathname, file);
      await pending.promise;
      items = [active];
      return route.fulfill({ status: 204 });
    }
    assert.equal(request.method(), 'GET');
    if (pathname === path) {
      assert.equal(searchParams.get('offset'), '0');
      assert.equal(searchParams.get('order'), 'desc');
      const limit = Number(searchParams.get('limit'));
      assert.ok(Number.isInteger(limit) && limit > 0 && limit >= items.length && limit <= 100);
      return route.fulfill({ json: { revision: String(items.length).repeat(16), total: items.length, items } });
    }
    if (pathname === file + '/thumbnail') return route.fulfill({ contentType: 'image/png', body: poster });
    if (pathname === file + '/info') {
      infos++;
      return route.fulfill({ json: { recording: finished, width: 1280, height: 720, codec: 'h264', fps: 30, frames: 1260 } });
    }
    if (pathname === file + '/download') return route.fulfill({ contentType: 'video/mp4', body: video,
      headers: { 'content-disposition': 'attachment; filename="' + finished.name + '"' } });
    assert.equal(pathname, file + '/video');
    videos++;
    return route.fulfill({ contentType: 'video/mp4', body: video });
  };

  const card = item => page.locator('article.logs-card--screen[data-record="' + item.id + '"]');
  const menu = item => card(item).locator('button[aria-haspopup=menu]');
  const action = async name => {
    await menu(finished).click();
    await page.getByRole('menuitem', { name }).click();
  };
  const close = async dialog => {
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
  };
  const inspect = async (name, surface) => {
    await checkAccessibility(page);
    assert.ok(await surface.evaluate(el => [document.documentElement, el,
      ...el.querySelectorAll('.logs-card, .cw-dialog__body, .cw-dialog__foot, .cw-media-controls')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + width + '.png'), animations: 'disabled',
    });
  };

  await page.route(pattern, respond);
  try {
    if (width === 320) await page.goto(base + '/#/logs?filter=screen');
    else {
      await page.goto(base + '/logs');
      await page.locator('[data-filter=recordings] button').last().click();
    }
    const row = card(finished);
    await row.locator('img').evaluate(img => img.decode());
    assert.equal(await card(active).getAttribute('data-active'), 'true');
    assert.equal(await card(active).locator('button.logs-screen-card__thumb, a[download]').count(), 0);
    await inspect('recordings', page.locator('.device-logs'));
    if (width === 844) return;

    const info = /^(파일 정보|File info|文件信息)$/;
    await menu(active).press('Enter');
    await page.getByRole('menuitem', { name: info }).waitFor();
    assert.equal(await page.getByRole('menuitem').count(), 1);
    await page.getByRole('menuitem', { name: info }).click();
    const partial = page.locator('dialog.logs-file-dialog');
    await partial.getByText(active.name, { exact: true }).waitFor();
    await close(partial);
    assert.equal(infos, 0);
    await action(info);
    const details = page.locator('dialog.logs-file-dialog');
    await details.locator('dl').filter({ hasText: /h\.?264/i }).filter({ hasText: '1260' }).waitFor();
    assert.equal(infos, 1);
    await inspect('recording-info', details);
    await close(details);

    // Chrome can bypass page.route for native downloads. Allow the click to
    // bubble through the card, then suppress only the browser's file transfer.
    const download = row.locator('a[download]');
    assert.equal(await download.evaluate(link => link.href), base + file + '/download');
    assert.equal(await download.getAttribute('download'), finished.name);
    const prevented = await download.evaluateHandle(link => {
      const clicks = [];
      const record = event => {
        if (!event.composedPath().includes(link)) return;
        clicks.push(event.defaultPrevented);
        event.preventDefault();
        if (clicks.length === 2) window.removeEventListener('click', record);
      };
      window.addEventListener('click', record);
      return clicks;
    });
    await download.dblclick();
    assert.deepEqual(await prevented.jsonValue(), [false, true], 'only the first click may download');
    await prevented.dispose();
    assert.equal(await page.locator('dialog[open]').count(), 0);
    assert.equal(videos, 0);
    assert.deepEqual(deletes, []);

    // Hit the metadata, outside the thumbnail, through the stretched play button.
    const meta = row.locator('.logs-card__meta');
    await meta.scrollIntoViewIfNeeded();
    const box = await meta.boundingBox();
    const point = [box.x + box.width / 2, box.y + box.height / 2];
    if (width === 320) await page.touchscreen.tap(...point);
    else await page.mouse.click(...point);
    const player = page.locator('dialog.log-player');
    await page.waitForFunction(() => document.querySelector('dialog.log-player video')?.readyState >= 2);
    assert.equal(await player.locator('a[download]').evaluate(link => link.href), base + file + '/download');
    assert.ok(videos > 0);
    assert.equal(new URL(page.url()).searchParams.get('video'), finished.id);
    await inspect('recording-player', player);
    await page.reload();
    await page.waitForFunction(() => document.querySelector('dialog.log-player video')?.readyState >= 1);
    await close(player);
    assert.equal(new URL(page.url()).searchParams.get('video'), null);
    assert.equal(new URL(page.url()).searchParams.get('filter'), 'screen');
    if (width !== 320) return;

    const confirm = page.locator('dialog.logs-delete-dialog');
    const remove = /^(삭제|Delete|删除)$/;
    await action(remove);
    assert.ok((await confirm.innerText()).includes(finished.name));
    await inspect('recording-delete', confirm);
    await confirm.locator('.cw-dialog__foot .cw-btn--secondary').click();
    await confirm.waitFor({ state: 'hidden' });
    assert.deepEqual(deletes, []);
    await action(remove);
    const accept = confirm.locator('.cw-dialog__foot .cw-btn--danger');
    await Promise.all([page.waitForRequest(req => req.method() === 'DELETE'), accept.dblclick()]);
    assert.ok(await accept.isDisabled());
    pending.resolve();
    await confirm.waitFor({ state: 'hidden' });
    await row.waitFor({ state: 'detached' });
    await menu(active).and(page.locator(':focus')).waitFor();
    assert.deepEqual(deletes, [file]);

    items = [];
    await page.reload();
    await page.locator('[data-empty=recordings]').waitFor();
    assert.equal(await card(active).count(), 0);
  } finally {
    pending.resolve();
    await page.unroute(pattern, respond);
  }
}
