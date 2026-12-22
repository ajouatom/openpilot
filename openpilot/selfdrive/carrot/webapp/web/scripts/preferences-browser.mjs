import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { preferenceLabels } from '../apps/web/src/device/preferences/labels.ts';

const prefs = '/api/v1/web-settings';
const upload = prefs + '/upload';
const initial = {
  web_language: '', web_sound_enabled: false, web_sound_volume: '1.00',
  vision_display_mode: 'normal', replay_hud_visible: false, replay_insights_tab: 'events',
};

export async function exercisePreferences(page, base, check) {
  await page.goto(base + '/drive');
  const t = preferenceLabels[await page.locator('html').getAttribute('lang')];
  const select = async (label, option) => {
    await page.getByRole('combobox', { name: label, exact: true }).click();
    await page.getByRole('listbox', { name: label, exact: true }).getByRole('option', { name: option, exact: true }).click();
  };
  const enabled = value => page.locator('main [data-value="' + value + '"]:enabled').waitFor();
  const toggle = async label => {
    const target = page.getByRole('switch', { name: label, exact: true });
    await target.click();
    await target.and(page.locator('[aria-checked=true]:enabled')).waitFor();
  };
  await page.locator('.drive-dock').getByRole('button', { name: t.sound, exact: true }).click();
  await enabled('normal');
  await select(t.display, t.crop);
  await enabled('crop');
  await toggle(t.sound);
  await page.locator('main .cw-number-field__readout').click();
  await page.locator('.cw-number-modal__input').fill('65');
  await page.locator('dialog[open]').getByRole('button', { name: t.apply, exact: true }).click();
  await page.locator('main .cw-number-field__readout').filter({ hasText: '65' }).waitFor();
  await check?.('drive');
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  await page.locator('.app-theme-toggle').click();
  const dialog = page.locator('dialog[open]');
  await dialog.getByRole('combobox', { name: t.webLanguage }).waitFor();
  await check?.('language');
  // An explicit local locale does not touch the device file.
  await select(t.browserLanguage, 'English');
  await page.locator('html[lang=en]').waitFor();
  await select(preferenceLabels.en.webLanguage, '한국어');
  await dialog.locator('[data-value="ko"]:enabled').waitFor();
  assert.equal(await page.locator('html').getAttribute('lang'), 'en');
  await select(preferenceLabels.en.browserLanguage, preferenceLabels.en.follow);
  await page.locator('html[lang=ko]').waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await page.locator('nav a[href="/logs"]:visible').click();
  await page.locator('main a[href="/logs?filter=dashcam"]').click();
  const ko = preferenceLabels.ko;
  await toggle(ko.hud);
  await select(ko.tab, ko.graphs);
  await enabled('graphs');
  await check?.('replay');
  await page.locator('main [data-route-back]').click();
  await page.getByRole('button', { name: ko.reset, exact: true }).click();
  await dialog.getByText(ko.resetHelp).waitFor();
  await check?.('upload');
  await dialog.getByRole('button', { name: ko.reset }).click();
  await page.getByText(ko.cleared).waitFor();
  await page.reload();
  await page.getByText(ko.none, { exact: true }).waitFor();
  assert.equal(await page.locator('html').getAttribute('lang'), 'ko');
  await page.goto(base + '/intro');
  await page.locator('html[lang=ko]').waitFor();
}

export async function checkPreferences(page, base, checkAccessibility) {
  const data = { ...initial };
  const writes = [];
  let stored = true;
  let readOnly = false;
  const api = base + '/api/v1/**';
  const respond = async route => {
    const request = route.request();
    const path = new URL(request.url()).pathname;
    if (path === '/api/v1/capabilities') {
      const caps = await (await route.fetch()).json();
      caps.supported_features.push('read_preferences', 'read_upload_preference');
      if (!readOnly) caps.supported_features.push('update_preferences', 'reset_upload_preference');
      return route.fulfill({ json: caps });
    }
    if (path !== prefs && path !== upload) return route.fallback();
    if (request.method() === 'GET') return route.fulfill({ json: path === prefs ? data : { stored } });
    assert.ok(!readOnly);
    if (path === upload) {
      assert.ok(stored);
      assert.equal(request.method(), 'DELETE');
      stored = false;
      return route.fulfill({ status: 204 });
    }
    assert.equal(request.method(), 'PATCH');
    const patch = request.postDataJSON();
    assert.equal(Object.keys(patch).length, 1);
    writes.push(patch);
    Object.assign(data, patch);
    // Receipt loss must be resolved by a read, never a duplicate save.
    if ('web_sound_enabled' in patch) return route.abort();
    return route.fulfill({ json: data });
  };
  await page.route(api, respond);
  try {
    const width = page.viewportSize().width;
    await exercisePreferences(page, base, async name => {
      await checkAccessibility();
      assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false);
      if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
        path: resolve(process.env.CARROT_SCREENSHOTS, 'preferences-' + name + '-' + width + '.png'),
      });
    });
    await page.getByRole('heading', { name: 'Carrot Pilot 첫 설정' }).waitFor();
    assert.deepEqual(writes, [
      { vision_display_mode: 'crop' }, { web_sound_enabled: true }, { web_sound_volume: '0.65' },
      { web_language: 'ko' }, { replay_hud_visible: true }, { replay_insights_tab: 'graphs' },
    ]);
    assert.equal(stored, false);
    if (width === 320) {
      await page.goto(base + '/logs?filter=dashcam&sort=oldest');
      await page.locator('main [data-value=graphs]').waitFor();
      await page.goto(base + '/logs?filter=screen&video=sample');
      await page.locator('.device-connection[data-state=connected]').waitFor();
      assert.equal(await page.locator('main .preference-list').count(), 0);
      await page.goto(base + '/logs?sort=oldest');
      await page.getByText(preferenceLabels.ko.none, { exact: true }).waitFor();
    }
    readOnly = true;
    await page.goto(base + '/drive');
    await page.locator('.drive-dock').getByRole('button', { name: preferenceLabels.ko.sound, exact: true }).click();
    await page.locator('main [data-value="crop"]:disabled').waitFor();
    assert.ok(await page.getByRole('switch', { name: preferenceLabels.ko.sound, exact: true }).isDisabled());
    await page.keyboard.press('Escape');
    await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  } finally {
    await page.unroute(api, respond);
  }
}
