import assert from 'node:assert/strict';
import { videos } from './recording-browser.mjs';

export async function checkRecent(page, api, { trip, segments, tile, marked, writes }) {
  const player = page.locator('dialog.device-logs__player');
  const select = player.locator('.log-player__segments .cw-select');
  const controls = player.locator('.cw-media-controls');
  const previous = controls.getByRole('button', { name: /^(이전 구간|Previous segment|上一段)$/ });
  const next = controls.getByRole('button', { name: /^(다음 구간|Next segment|下一段)$/ });
  const menu = player.locator('.log-player__menu .cw-action-menu__trigger');
  const send = page.getByRole('menuitem', { name: /^(현재 구간 전송|Send this segment|发送当前片段)$/ });
  const opener = tile(1).locator('button.logs-segment-tile__main');
  const last = segments.length - 1;
  const video = videos().mp4;
  const prefix = api + 'segments/';
  const media = route => {
    const [segment, , kind] = route.request().url().slice(prefix.length).split('/');
    if (kind === 'video') return route.fulfill({ contentType: 'video/mp4', body: video });
    const { index } = segments.find(item => item.segment === segment);
    const log = index === last ? 'rlog' : 'qlog';
    return route.fulfill({ json: { segment, index, files: [
      { kind: 'video', format: 'mp4', name: 'qcamera.mp4', size: video.length },
      { kind: log, format: 'raw', name: log, size: 1024 },
    ] } });
  };
  const previews = [];
  const preview = route => {
    const request = route.request();
    assert.equal(request.method(), 'POST');
    assert.equal(request.url(), api + 'upload/preview');
    previews.push(request.postDataJSON());
    return route.fulfill({ json: {
      stamp: '1'.repeat(64), target: new URL(api).origin, file_counts: { qcamera: 1, rlog: 1, other: 0 },
      segments: [{ segment: segments[last].segment, files: 2, bytes: video.length + 1024, names: ['qcamera.mp4', 'rlog'] }],
    } });
  };
  const ready = async index => {
    await page.waitForFunction(src => {
      const el = document.querySelector('dialog.device-logs__player video');
      return el?.currentSrc === src && el.readyState >= 2 && el.videoWidth > 0;
    }, prefix + segments[index].segment + '/sources/video');
    await select.getByText((index + 1) + ' / ' + segments.length, { exact: true }).waitFor();
  };
  const jump = async index => {
    await select.click();
    const options = player.getByRole('option');
    assert.equal(await options.count(), segments.length);
    assert.match(await options.nth(index).innerText(), new RegExp('^' + (index + 1) + ' · \\d{2}:\\d{2}$'));
    await options.nth(index).click();
    await ready(index);
  };
  const before = writes.length;
  const expected = (...indices) => indices.map(index => ({ segment: segments[index].segment }));
  const gate = Promise.withResolvers();
  let fail = false;
  const hold = async route => {
    if (fail) return route.fulfill({ status: 503 });
    if (route.request().postDataJSON().segment === segments[last].segment) await gate.promise;
    return route.fallback();
  };
  await page.route(prefix + '**', media);
  await page.route(api + 'upload**', preview);
  try {
    const list = page.url();
    await opener.click();
    await ready(1);
    await marked(1).waitFor();
    assert.equal(new URL(page.url()).searchParams.get('video'), segments[1].segment);
    await menu.click();
    await page.getByRole('menuitemcheckbox').first().waitFor();
    assert.equal(await send.count(), 0, 'qlog alone is not eligible for transfer');
    await page.keyboard.press('Escape');
    const dialog = await player.elementHandle();
    const fits = () => player.evaluate(el => [el, ...el.querySelectorAll('.cw-dialog__head, .cw-media-controls')]
      .every(node => node.scrollWidth <= node.clientWidth + 1));
    assert.ok(await fits(), 'segment controls overflow');
    const viewport = page.viewportSize();
    if (viewport.width === 320) {
      await page.setViewportSize({ width: 280, height: viewport.height });
      assert.ok(await fits(), 'narrow segment controls overflow');
      await page.setViewportSize(viewport);
    }
    await previous.click();
    await ready(0);
    await marked(0).waitFor();
    assert.ok(await previous.isDisabled());
    assert.equal(await page.evaluate(() => document.activeElement?.className), 'log-player__surface',
      'a control that turned off must not drop the focus');
    await next.click();
    await ready(1);
    await marked(1).waitFor();
    await next.focus();
    await jump(last);
    assert.ok(await next.isDisabled());
    assert.equal(await tile(last).count(), 0, 'player navigation paged the catalog');
    await menu.click();
    await send.click();
    const upload = page.locator('dialog.log-send');
    await upload.locator('.log-send__files summary').click();
    assert.deepEqual(await upload.locator('li bdi').allTextContents(), [segments[last].segment]);
    assert.deepEqual(previews, [{
      route: trip.route, revision: 'b01dcafe01234567', all: false, ids: [String(last)], include_all: false,
    }]);
    await page.keyboard.press('Escape');
    await upload.waitFor({ state: 'detached' });
    if (page.viewportSize().width === 1280) {
      await controls.locator('button[aria-haspopup=dialog]').click();
      const download = page.locator('dialog.log-download');
      const ids = await download.locator('.cw-dialog__foot a[download]').evaluate(link => new URL(link.href).searchParams.get('ids'));
      assert.equal(ids, String(last), 'download must use the current off-page segment');
      await page.keyboard.press('Escape');
      await download.waitFor({ state: 'detached' });
    }

    // Keep one write pending through Back. Closing must not race or drop the final write.
    await jump(0);
    await page.route(api + 'recent', hold);
    const [request] = await Promise.all([page.waitForRequest(api + 'recent'), jump(last)]);
    assert.deepEqual(request.postDataJSON(), expected(last)[0]);
    await jump(2);
    assert.ok(await dialog.evaluate(el => el.isConnected && el.open), 'segment switch replaced the dialog');
    await dialog.dispose();
    // Changing clips adds no step: one Back leaves the player.
    await page.goBack();
    await player.waitFor({ state: 'detached' });
    assert.equal(page.url(), list);
    assert.ok(await opener.evaluate(el => el === document.activeElement));
    assert.deepEqual(writes.slice(before), expected(1, 0, 1, last, 0));
    gate.resolve();
    await marked(2).waitFor();
    assert.deepEqual(writes.slice(before), expected(1, 0, 1, last, 0, last, 2));
    assert.ok(await tile(0).getByRole('checkbox').isChecked());
    assert.ok(!await tile(2).getByRole('checkbox').isChecked());
    if (page.viewportSize().width === 320) {
      fail = true;
      await opener.click();
      await ready(1);
      await page.keyboard.press('Escape');
      await player.waitFor({ state: 'detached' });
      await page.locator('[data-error=recent][role=alert]').waitFor();
      assert.ok(await marked(2).isVisible(), 'failed write must preserve the confirmed mark');
    }
  } finally {
    gate.resolve();
    await page.unroute(api + 'recent', hold);
    await page.unroute(prefix + '**', media);
    await page.unroute(api + 'upload**', preview);
  }
}
