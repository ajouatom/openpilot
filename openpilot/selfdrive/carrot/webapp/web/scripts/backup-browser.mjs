import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/backup/labels.ts';

export async function checkBackup(page, base, checkAccessibility) {
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/system/backup';
  const values = { ShowCustomBrightness: 42, SoundVolumeAdjust: 20, LegacySetting: 1 };
  const label = { title: { ko: '화면 밝기', en: 'Screen brightness', zh: '屏幕亮度' }, default: 100, display_unit: 'percent' };
  const json = JSON.stringify(values);
  // CQR4 encoded from the same synthetic values, including a key the device no longer knows.
  const payload = 'CQR4:6BFGPC0PNOFF%J6JRU15LU-HED4EH52W6T1030B25:D868CB55E654';
  const damaged = payload.slice(0, -1) + '0';
  const previews = [];
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features.push('download_backup', 'get_backup_qr', 'preview_backup');
    return route.fulfill({ json: data });
  };
  const endpoint = url => url.href.startsWith(api) || url.href.startsWith(base + '/api/v1/settings/');
  const respond = async route => {
    const request = route.request();
    assert.ok(!(await request.headerValue('authorization')) && !(await request.headerValue('cookie')));
    if (request.url() === api + '/qr') {
      assert.equal(request.method(), 'GET');
      return route.fulfill({ json: { payload, count: Object.keys(values).length } });
    }
    assert.equal(request.url(), api + '/preview');
    assert.equal(request.method(), 'POST');
    const body = request.postDataJSON();
    previews.push(body);
    if (body.payload === damaged) return route.fulfill({
      status: 400, contentType: 'application/problem+json',
      json: { type: 'about:blank', title: 'Bad Request', status: 400, request_id: '14', code: 'INVALID_REQUEST' },
    });
    return route.fulfill({ json: {
      changes: [{ key: 'ShowCustomBrightness', label, current: '37', value: '42' }], same: 1, skipped: ['LegacySetting'],
    } });
  };
  const field = id => page.locator('[data-backup="' + id + '"]');
  const shot = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'),
    });
  };
  await page.route(capabilities, features, { times: 1 });
  await page.route(endpoint, respond);
  try {
    await page.goto(base + '/system/backup');
    assert.equal(await field('file').evaluate(link => link.href), base + '/download/params_backup.json');
    const lang = await page.locator('html').getAttribute('lang');
    const t = labels[lang];
    assert.ok(await field('file').evaluate(link => link.hasAttribute('download')));
    await field('qr').locator('button').click();
    await field('image').waitFor();
    const src = await field('image').evaluate(async image => {
      await image.decode();
      return image.currentSrc;
    });
    assert.ok(src.startsWith('blob:' + base + '/'));
    assert.match(await field('png').getAttribute('href'), /^data:image\/png;base64,/);
    assert.equal(await field('payload').inputValue(), payload);
    await shot('backup-qr');
    const [download] = await Promise.all([page.waitForEvent('download'), field('png').click()]);
    const png = await readFile(await download.path());
    await page.keyboard.press('Escape');
    await page.locator('dialog[open]').waitFor({ state: 'hidden' });

    // Reject broken images locally, then send only the text decoded from the downloaded PNG.
    assert.ok(!(await field('upload').getAttribute('accept')).includes('image/'));
    await field('scan').setInputFiles({ name: 'broken.png', mimeType: 'image/png', buffer: png.subarray(0, 8) });
    await field('error').filter({ hasText: t.imageError }).waitFor();
    assert.equal(previews.length, 0);
    await field('scan').setInputFiles({ name: 'backup.png', mimeType: 'image/png', buffer: png });
    await field('summary').filter({ hasText: t.summary.replace(/\{\w+\}/g, '1') }).waitFor();
    assert.deepEqual(await field('change').locator('th, td').allInnerTexts(), [label.title[lang === 'zh-Hans' ? 'zh' : lang], '37', '42']);
    await field('skipped').locator('summary').click();
    assert.match(await field('skipped').innerText(), /LegacySetting/);
    await shot('backup-preview');

    await field('text').fill(damaged);
    await field('summary').waitFor({ state: 'hidden' });
    await field('preview').locator('button').click();
    await field('error').filter({ hasText: t.invalid }).waitFor();
    assert.equal(await field('change').count(), 0);
    await shot('backup-error');
    await field('upload').setInputFiles({ name: 'backup.json', mimeType: 'application/json', buffer: Buffer.from(json) });
    await field('summary').waitFor();
    assert.equal(await field('error').isVisible(), false);
    assert.deepEqual(previews, [{ payload }, { payload: damaged }, { payload: json }]);

    await page.reload();
    await field('unsupported').waitFor();
    assert.equal(await field('file').count(), 0);
  } finally {
    await page.unroute(capabilities, features);
    await page.unroute(endpoint, respond);
  }
}
