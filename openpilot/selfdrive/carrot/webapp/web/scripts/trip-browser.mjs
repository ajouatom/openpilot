import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { checkAccessibility } from './accessibility.mjs';
import { replayBzip2 } from './replay-fixture.mjs';
import { videos } from './recording-browser.mjs';

// The catalog contains 43 segments. Only #1 is checked and #43 has never
// been paged into the list. Both must contribute to the drive total.
export async function checkTrip(page, api, card, segments) {
  const first = segments[0];
  const last = segments.at(-1);
  const trigger = card.locator('.logs-selection__trip');
  const dialog = page.locator('dialog.log-trip');
  const player = page.locator('dialog.device-logs__player');
  const reads = [];
  const video = videos().mp4;
  const broken = replayBzip2.subarray(0, replayBzip2.length - 80);
  const files = { video: ['mp4', video], qlog: ['bzip2', replayBzip2], rlog: ['bzip2', replayBzip2] };
  const pattern = api + 'segments/**';
  let hold;
  let unavailable = false;
  const respond = route => {
    const [id, , kind] = route.request().url().slice((api + 'segments/').length).split('/');
    const item = segments.find(s => s.segment === id);
    const usable = !unavailable && (item === first || item === last);
    const payload = key => item === first && key === 'qlog' ? broken : files[key][1];
    if (!kind) {
      return route.fulfill({ json: {
        segment: id, index: item.index, files: (usable ? Object.keys(files) : ['video']).map(key => ({
          kind: key, name: key, format: files[key][0], size: payload(key).length,
        })),
      } });
    }
    reads.push([item.index, kind]);
    if (hold) return hold(route);
    return route.fulfill({ body: payload(kind), contentType: kind === 'video' ? 'video/mp4' : 'application/octet-stream' });
  };
  await page.route(pattern, respond);
  try {
    await trigger.click();
    await dialog.locator('.log-trip__metrics').waitFor();
    assert.deepEqual(reads, [[first.index, 'qlog'], [first.index, 'rlog'], [last.index, 'qlog']]);
    assert.match(await dialog.getByRole('status').innerText(), /2.*43|43.*2/);
    const metrics = await dialog.locator('.log-trip__metrics dd').allTextContents();
    assert.deepEqual(metrics, ['0:08', '0.11 km', '49.8 km/h', '54.0 km/h']);
    await dialog.locator('.log-trip__events summary').click();
    const events = dialog.locator('.log-trip__events button');
    assert.equal(await events.count(), 2);
    await checkAccessibility(page);
    assert.ok(await dialog.evaluate(el => [el, el.querySelector('.cw-dialog__body'), ...el.querySelectorAll('dl, details')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'trip summary overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'trip-' + page.viewportSize().width + '.png'), animations: 'disabled',
    });
    await events.last().click();
    await page.waitForFunction(() => {
      const video = document.querySelector('dialog.device-logs__player video');
      return video?.readyState >= 2 && !video.seeking && video.currentTime >= 1;
    });
    assert.ok(reads.some(([index, kind]) => index === last.index && kind === 'video'));
    await player.locator('.replay-side').waitFor();
    await player.locator('.log-player__segments').getByText(segments.length + ' / ' + segments.length, { exact: true }).waitFor();
    assert.equal(new URL(page.url()).searchParams.get('analysis'), '1');
    assert.equal(await dialog.count(), 0, 'the player replaces the summary');
    await page.goBack();
    await player.waitFor({ state: 'detached' });
    assert.ok(await trigger.evaluate(el => el === document.activeElement));
    assert.equal(await card.locator('.logs-selection__fraction').textContent(), '1 / ' + segments.length);

    if (page.viewportSize().width === 320) {
      // No readable log. Retrying should start a fresh scan, and closing
      // while the first file is still downloading must terminate its worker.
      unavailable = true;
      await trigger.click();
      await dialog.getByRole('alert').waitFor();
      assert.equal(await dialog.locator('.log-trip__metrics').count(), 0);
      unavailable = false;
      const started = page.waitForEvent('worker', { predicate: worker => worker.url().includes('log.worker') });
      const held = new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error('Trip request did not start')), 8000);
        hold = route => { clearTimeout(timer); resolve(route); };
      });
      await dialog.locator('.cw-dialog__body button').click();
      const [worker, request] = await Promise.all([started, held]);
      const closed = worker.waitForEvent('close', { timeout: 5000 });
      await page.keyboard.press('Escape');
      await closed;
      await request.abort().catch(() => {});
      await dialog.waitFor({ state: 'detached' });
    }
  } finally {
    await page.unroute(pattern, respond);
  }
}
