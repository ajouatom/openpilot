import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { visionConfigFixture, visionStatusFixture } from '../packages/protocol/test/vision-fixture.mjs';
import { labels } from '../apps/web/src/device/vision/labels.ts';

export async function checkVision(page, base, checkAccessibility) {
  const path = base + '/system/models?panel=onnx';
  const api = base + '/xiaoge/api/**';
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
  const image = panel.locator('.device-vision__scene img');
  const task = name => panel.locator('[data-task=' + name + '] button');
  const shot = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement, ...document.querySelectorAll('dialog[open] .cw-dialog__body')]
      .every(el => el.scrollWidth <= el.clientWidth + 1)), name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'),
    });
  };
  await page.goto(base + '/system/models');
  await page.getByRole('tab', { name: 'ONNX' }).click();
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
  await panel.locator('[data-vision=bsd]').getByText(t.left + ' · ' + t.detected).waitFor();
  // Saved regions are drawn over the wide photo only.
  assert.equal(await panel.locator('.device-vision__scene polygon').count(), 2);
  await shot('vision');
  await panel.locator('[data-action=enlarge] button').click();
  await page.locator('dialog[open] .device-vision__scene img').evaluate(img => img.decode());
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  await task('raw').click();
  await page.locator('.device-vision__json').waitFor();
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  const dialog = page.locator('dialog[open]');
  for (const [name, fields] of [['lane', 2], ['bsd', 3]]) {
    await task(name).click();
    await dialog.locator('.cw-number-field__value').first().waitFor();
    assert.equal(await dialog.locator('.cw-number-field').count(), fields);
    await shot('vision-' + name);
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    await panel.locator('[data-task=' + name + '] button:focus').waitFor();
  }
  await task('editor').click();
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
  // An empty side has nothing to copy across. Both steps can be undone.
  await dialog.locator('.vision-editor__mirror').click();
  await dialog.locator('.vision-editor__save:enabled').waitFor();
  await dialog.locator('.vision-editor__clear').click();
  assert.equal(await markers.count(), 0);
  assert.ok(await dialog.locator('.vision-editor__mirror').isDisabled());
  for (let i = 0; i < 2; i++) await dialog.locator('.vision-editor__undo').click();
  await dialog.locator('.vision-editor__save:disabled').waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  assert.deepEqual(photos, ['wide']);
  // Closing keeps unsaved points. The row says so and the editor opens on them again.
  await task('editor').getByText(t.changed).waitFor({ state: 'detached' });
  await task('editor').click();
  await add.click();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await task('editor').getByText(t.changed).waitFor();
  await task('editor').click();
  await dialog.locator('.vision-editor__save:enabled').waitFor();
  assert.equal(await markers.count(), total);
  // Restoring asks inside the same dialog, and its cancel returns to the button that asked.
  await dialog.locator('.vision-editor__reset').click();
  await dialog.locator('.vision-editor__cancel:focus').waitFor();
  await shot('vision-reset');
  await dialog.locator('.vision-editor__cancel').click();
  await dialog.locator('.vision-editor__reset:focus').waitFor();
  await dialog.locator('.vision-editor__undo').click();
  await dialog.locator('.vision-editor__save:disabled').waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  waiting = true;
  const camera = panel.getByRole('group', { name: t.camera });
  await camera.getByText(t.road, { exact: true }).click();
  await panel.getByText(t.frame).waitFor();
  await panel.locator('[data-vision=lane]').getByText(t.left + ' · ' + t.solid).waitFor();
  assert.ok(await task('editor').isEnabled());
  assert.equal(await image.count(), 0);
  waiting = false;
  await panel.locator('[data-action=refresh-photo] button').click();
  await image.evaluate(img => img.decode());
  assert.deepEqual(photos, ['wide', 'road', 'road']);
  // The areas belong to the wide camera, so the editor takes its own photo from here.
  await task('editor').click();
  await dialog.locator('.vision-editor__scene').waitFor();
  assert.deepEqual(photos, ['wide', 'road', 'road', 'wide']);
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  status.lane.resultFresh = false;
  await panel.locator('[data-vision=lane]').getByText(t.unknown).first().waitFor();
  assert.equal(await panel.locator('[data-vision=lane]').getByText(t.solid).count(), 0);
  // Each tab is one step, and the old address still opens this one.
  await page.goBack();
  await page.waitForURL(base + '/system/models');
  await panel.waitFor({ state: 'detached' });
  await page.goto(base + '/xiaoge/');
  await page.waitForURL(path);
  await panel.waitFor();
  await page.locator('main').getByRole('tab').first().click();
  await page.waitForURL(base + '/system/models?panel=library');
  await panel.waitFor({ state: 'detached' });
  await page.unroute(api);
}
