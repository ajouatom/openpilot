import assert from 'node:assert/strict';
import { videos } from './recording-browser.mjs';

export async function checkRecent(page, api, { segments, tile, marked, writes }) {
  const player = page.locator('dialog.device-logs__player');
  const select = player.locator('.log-player__segments .cw-select');
  const controls = player.locator('.cw-media-controls');
  const previous = controls.getByRole('button', { name: /^(이전 구간|Previous segment|上一段)$/ });
  const next = controls.getByRole('button', { name: /^(다음 구간|Next segment|下一段)$/ });
  const opener = tile(1).locator('button.logs-segment-tile__main');
  const last = segments.length - 1;
  const video = videos().mp4;
  const prefix = api + 'segments/';
  const media = route => {
    const [segment, , kind] = route.request().url().slice(prefix.length).split('/');
    if (kind === 'video') return route.fulfill({ contentType: 'video/mp4', body: video });
    const { index } = segments.find(item => item.segment === segment);
    return route.fulfill({ json: { segment, index, files: [
      { kind: 'video', format: 'mp4', name: 'qcamera.mp4', size: video.length },
    ] } });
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
  try {
    await opener.click();
    await ready(1);
    const dialog = await player.elementHandle();
    assert.equal(writes.length, before, 'opening a segment should not mark it');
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
    await marked(1).waitFor();
    assert.ok(await previous.isDisabled());
    await next.click();
    await ready(1);
    await marked(0).waitFor();
    await jump(last);
    await marked(1).waitFor();
    assert.ok(await next.isDisabled());
    assert.equal(await tile(last).count(), 0, 'player navigation paged the catalog');
    if (page.viewportSize().width === 1280) {
      await controls.locator('button[aria-haspopup=dialog]').click();
      const download = page.locator('dialog.log-download');
      const ids = await download.locator('.cw-dialog__foot a[download]').evaluate(link => new URL(link.href).searchParams.get('ids'));
      assert.equal(ids, String(last), 'download must use the current off-page segment');
      await page.keyboard.press('Escape');
      await download.waitFor({ state: 'detached' });
    }

    // Keep the off-page write pending through Back. Closing must not race or drop the final write.
    await page.route(api + 'recent', hold);
    const [request] = await Promise.all([page.waitForRequest(api + 'recent'), jump(2)]);
    assert.deepEqual(request.postDataJSON(), expected(last)[0]);
    assert.ok(await dialog.evaluate(el => el.isConnected && el.open), 'segment switch replaced the dialog');
    await dialog.dispose();
    await page.goBack();
    await player.waitFor({ state: 'detached' });
    assert.ok(await opener.evaluate(el => el === document.activeElement));
    assert.deepEqual(writes.slice(before), expected(1, 0, 1));
    gate.resolve();
    await marked(2).waitFor();
    assert.deepEqual(writes.slice(before), expected(1, 0, 1, last, 2));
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
  }
}
