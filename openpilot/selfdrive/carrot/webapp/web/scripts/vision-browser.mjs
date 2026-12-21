import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { visionConfigFixture, visionStatusFixture } from '../packages/protocol/test/vision-fixture.mjs';
import { labels } from '../apps/web/src/device/vision/labels.ts';

export async function checkVision(page, base, checkAccessibility) {
  const path = base + '/xiaoge/';
  const api = path + 'api/**';
  const status = visionStatusFixture();
  const jpeg = await readFile(new URL('../apps/web/src/entities/logs/media/road-1.jpg', import.meta.url));
  let failure = 'vision_unavailable';
  let waiting = false;
  const photos = [];
  await page.route(api, async route => {
    const url = new URL(route.request().url());
    assert.equal(route.request().method(), 'GET');
    if (url.pathname.endsWith('/status')) {
      if (failure) return route.fulfill({ status: failure === 'vision_timeout' ? 504 : 503,
        json: { error: failure, code: failure } });
      return route.fulfill({ json: status });
    }
    if (url.pathname.endsWith('/config')) return route.fulfill({ json: visionConfigFixture() });
    assert.ok(url.pathname.endsWith('/snapshot'));
    photos.push(url.searchParams.get('stream'));
    if (waiting) return route.fulfill({ status: 503, json: { error: 'no road camera frame available' } });
    return route.fulfill({ contentType: 'image/jpeg', headers: { 'content-length': String(jpeg.length) }, body: jpeg });
  });
  const panel = page.locator('.device-vision');
  const image = panel.locator('.device-vision__frame img');
  const shot = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement, ...document.querySelectorAll('dialog[open] .cw-dialog__body')]
      .every(el => el.scrollWidth <= el.clientWidth + 1)), name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'),
    });
  };
  await page.goto(base + '/system/models');
  await page.locator('main a[href="/xiaoge/"]').click();
  await page.waitForURL(path);
  const t = labels[await page.locator('html').getAttribute('lang')];
  await panel.getByText(t.unavailable).waitFor();
  assert.equal(photos.length, 0);
  failure = 'vision_timeout';
  await panel.getByText(t.retry).click();
  await panel.getByText(t.timeout).waitFor();
  failure = '';
  await panel.getByText(t.retry).click();
  await image.evaluate(img => img.decode());
  await panel.getByText(t.detected, { exact: true }).waitFor();
  await shot('vision');
  await panel.locator('.device-vision__frame button').click();
  await page.locator('dialog[open] .device-vision__zoom').evaluate(img => img.decode());
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  await panel.locator('summary').click();
  await panel.getByText(t.raw).click();
  await page.locator('.device-vision__json').waitFor();
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  const dialog = page.locator('dialog[open]');
  await panel.locator('.device-vision__tune').click();
  await dialog.locator('.cw-number-field__value').first().waitFor();
  await shot('vision-tuning');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await panel.locator('.device-vision__edit').click();
  await dialog.locator('.vision-editor__scene').waitFor();
  await shot('vision-editor');
  const scene = dialog.locator('.vision-editor__scene');
  const total = visionConfigFixture().poly_left.length + 1;
  const markers = scene.locator('g[data-active=true] rect');
  const bounds = await scene.boundingBox();
  const point = { x: bounds.width / 2, y: bounds.height / 2 };
  if (page.viewportSize().width === 320) await scene.tap({ position: point });
  else await scene.click({ position: point });
  await dialog.locator('.vision-editor__save:enabled').waitFor();
  assert.equal(await markers.count(), total);
  await dialog.locator('.vision-editor__undo').click();
  await dialog.locator('.vision-editor__save:disabled').waitFor();
  const add = dialog.locator('.vision-editor__add');
  await add.press('Enter');
  await dialog.locator('.vision-editor__save:enabled').waitFor();
  await dialog.locator('.vision-editor__undo').click();
  await dialog.locator('.vision-editor__save:disabled').waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  assert.deepEqual(photos, ['wide']);
  waiting = true;
  const camera = panel.getByRole('group', { name: t.camera });
  await camera.getByText(t.road, { exact: true }).click();
  await panel.getByText(t.frame).waitFor();
  await panel.getByText(t.solid).waitFor();
  assert.equal(await image.count(), 0);
  waiting = false;
  await panel.locator('.device-vision__refresh').click();
  await image.evaluate(img => img.decode());
  assert.deepEqual(photos, ['wide', 'road', 'road']);
  status.lane.resultFresh = false;
  await panel.getByText(t.unknown).first().waitFor();
  assert.equal(await panel.getByRole('progressbar').count(), 0);
  await page.goBack();
  await page.waitForURL(base + '/system/models');
  await panel.waitFor({ state: 'detached' });
  await page.unroute(api);
}
