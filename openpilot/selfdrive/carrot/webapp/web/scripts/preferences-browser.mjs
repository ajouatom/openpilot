import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { preferenceLabels } from '../apps/web/src/device/preferences/labels.ts';
import { cameraLabels } from '../apps/web/src/device/drive/camera-labels.ts';
import { uploadLabels } from '../apps/web/src/device/preferences/upload-labels.ts';

const prefs = '/api/v1/web-settings';
const upload = prefs + '/upload';
const initial = {
  web_language: '', web_sound_enabled: false, web_sound_volume: '1.00',
  vision_display_mode: 'normal', replay_hud_visible: false, replay_insights_tab: 'events',
};

const openVision = async page => {
  const { title } = cameraLabels[await page.locator('html').getAttribute('lang')];
  await page.getByRole('button', { name: title, exact: true }).click();
  await page.getByRole('dialog', { name: title, exact: true }).waitFor();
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
  const sound = page.locator('.drive-dock').getByRole('button', { name: t.sound, exact: true });
  await sound.and(page.locator('[aria-pressed=false]')).click();
  await sound.and(page.locator('[aria-pressed=true]')).waitFor();
  assert.equal(await page.locator('dialog[open]').count(), 0);
  await openVision(page);
  await enabled('normal');
  await select(t.display, t.crop);
  await enabled('crop');
  await page.locator('main .cw-number-field__readout').click();
  await page.locator('.cw-number-modal__input').fill('65');
  await page.locator('dialog[open]').getByRole('button', { name: t.apply, exact: true }).click();
  await page.locator('main .cw-number-field__readout').filter({ hasText: '65' }).waitFor();
  await check?.('drive');
  await page.keyboard.press('Escape');
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  await page.locator('.app-theme-toggle').click();
  const dialog = page.locator('dialog[open]');
  // One choice changes this browser at once and becomes the first language of others.
  const choose = async lang => {
    const [response] = await Promise.all([
      page.waitForResponse(reply => reply.url() === base + prefs && reply.request().method() === 'PATCH'),
      dialog.locator('.app-sheet-option[lang=' + lang + ']').click(),
    ]);
    assert.deepEqual(response.request().postDataJSON(), { web_language: lang });
    await page.locator('html[lang=' + lang + ']').waitFor();
    await dialog.locator('.app-sheet-option[lang=' + lang + '][aria-pressed=true]').waitFor();
    await response.finished();
  };
  await choose('en');
  await check?.('language');
  await choose('ko');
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
  const reset = page.getByRole('button', { name: ko.reset, exact: true });
  await reset.waitFor();
  await reset.click();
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

const targetFeatures = ['read_upload_target', 'update_upload_target', 'test_upload_target'];

async function checkUploadTarget(page, base, checkAccessibility) {
  const t = uploadLabels.ko;
  const section = page.locator('form.upload-preferences');
  const button = name => section.getByRole('button', { name, exact: true });
  const field = section.getByLabel(t.address, { exact: true });
  const draft = 'https://custom.invalid/upload/private-path';
  const target = { origin: 'https://stored.invalid', stored: true, revision: 'one',
    managed: false, default_origin: 'https://default.invalid' };
  const checks = [];
  const saves = [];
  const api = base + '/api/v1/**';
  const respond = async route => {
    const request = route.request();
    const path = new URL(request.url()).pathname;
    if (path === '/api/v1/capabilities') {
      const caps = await (await route.fetch()).json();
      caps.supported_features = ['capabilities', 'read_dashcam_routes', 'read_dashcam_segments', ...targetFeatures];
      return route.fulfill({ json: caps });
    }
    if (path === '/api/v1/logs/routes') return route.fulfill({ json: { revision: 'one', items: [], total: 0 } });
    if (path === upload + '/test') {
      assert.equal(request.method(), 'POST');
      checks.push(request.postDataJSON());
      return route.fulfill({ status: 204 });
    }
    if (path !== upload + '/target') return route.fallback();
    if (request.method() === 'GET') return route.fulfill({ json: target });
    assert.equal(request.method(), 'PATCH');
    saves.push(request.postDataJSON());
    if (saves.length === 1) {
      Object.assign(target, { origin: new URL(draft).origin, revision: 'two' });
      return route.fulfill({ json: target });
    }
    if (saves.length === 2) {
      Object.assign(target, { origin: 'https://other.invalid', revision: 'three' });
      return route.fulfill({ status: 409 });
    }
    Object.assign(target, { origin: target.default_origin, revision: 'four', stored: false });
    return route.abort();
  };
  await page.route(api, respond);
  try {
    await page.goto(base + '/system/web?tab=upload');
    await field.waitFor();
    const shows = value => page.waitForFunction(([label, text]) =>
      document.querySelector('form.upload-preferences input[aria-label="' + label + '"]')?.value === text, [t.address, value]);
    await shows(target.origin);
    assert.deepEqual(checks, []);
    await button(t.test).click();
    await section.getByText(t.connected).waitFor();
    assert.equal(saves.length, 0, 'an unchanged address needs no write');
    await field.fill('https://user@custom.invalid/path?bad');
    await button(t.test).click();
    await section.getByText(t.invalidAddress).waitFor();
    assert.equal(await field.getAttribute('aria-invalid'), 'true');
    assert.deepEqual([checks.length, saves.length], [1, 0]);
    // The test uses the stored address, so a changed one is saved first.
    await field.fill(draft);
    await button(t.test).click();
    await section.getByText(t.connected).waitFor();
    assert.deepEqual(checks, [{}, {}]);
    assert.equal(saves.length, 1);
    await shows(new URL(draft).origin);
    assert.ok(!(await page.content()).includes('private-path'));
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false);
    await field.fill('https://next.invalid');
    await field.press('Tab');
    await section.getByText(t.conflict).waitFor();
    await shows('https://other.invalid');
    // An empty field returns to the default. A lost answer is read again, never repeated.
    await field.fill('');
    await field.press('Tab');
    await section.getByText(t.unknown).waitFor();
    await shows(target.default_origin);
    assert.deepEqual(saves, [
      { address: draft, revision: 'one' }, { address: 'https://next.invalid', revision: 'two' },
      { address: '', revision: 'three' },
    ]);
    target.managed = true;
    await page.goto(base + '/system/web?tab=upload');
    await section.getByText(t.managed, { exact: false }).waitFor();
    assert.equal(await field.getAttribute('readonly'), '');
  } finally {
    await page.unroute(api, respond);
  }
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
      // Keep the legacy read/reset contract covered even when the test server supports the editor.
      caps.supported_features = caps.supported_features.filter(feature => !targetFeatures.includes(feature));
      caps.supported_features.push('read_preferences', 'read_upload_preference', 'read_camera_status');
      if (!readOnly) caps.supported_features.push('update_preferences', 'reset_upload_preference');
      return route.fulfill({ json: caps });
    }
    if (path === '/api/v1/drive/diagnostics') {
      return route.fulfill({ json: { phase: 'idle', camera: 'waiting', signaling: false, elapsed_s: 0, events: [] } });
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
      { web_sound_enabled: true }, { vision_display_mode: 'crop' }, { web_sound_volume: '0.65' },
      { web_language: 'en' }, { web_language: 'ko' }, { replay_hud_visible: true }, { replay_insights_tab: 'graphs' },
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
      await checkUploadTarget(page, base, checkAccessibility);
    }
    readOnly = true;
    await page.goto(base + '/drive');
    await page.locator('.drive-dock').getByRole('button', { name: preferenceLabels.ko.sound, exact: true }).click();
    await page.locator('.cw-toast[data-open=true]').getByText(preferenceLabels.ko.readOnly).waitFor();
    await openVision(page);
    await page.locator('main [data-value="crop"]:disabled').waitFor();
    await page.keyboard.press('Escape');
    await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  } finally {
    await page.unroute(api, respond);
  }
}
