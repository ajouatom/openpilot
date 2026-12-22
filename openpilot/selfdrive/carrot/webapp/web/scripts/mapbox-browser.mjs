import { checkAccessibility } from './accessibility.mjs';
// The local trial host has separate Params. Public-token network checks are
// covered by the in-memory Directions tests and must never run here.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { join } from 'node:path';
import { labels } from '../apps/web/src/device/mapbox/labels.ts';
import { copy } from '../apps/web/src/device/settings/labels.ts';

const target = '/system/diagnostics?focus=mapbox-token';
const keys = 'mapbox/tokens';
const example = 'sk.demo-local-only-credential.alpha';
const t = labels.ko;

async function inspect(page, name) {
  await checkAccessibility(page);
  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false);
  if (process.env.CARROT_SCREENSHOTS) {
    await page.screenshot({ path: join(process.env.CARROT_SCREENSHOTS, name + '.png') });
  }
}

export async function verifyMaps(page, api) {
  await page.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });
  await page.setViewportSize({ width: 320, height: 680 });
  await page.goto('/system');
  await page.locator('main a[href="/system/navigation"]').click();
  const pickers = page.locator('main [role=combobox]');
  const catalog = await api('settings/snapshot');
  for (const [index, key, value] of [[0, 'ClusterNaviMapType', 1], [1, 'ClusterNaviMapTheme', 2]]) {
    const picker = pickers.nth(index);
    await picker.click();
    const saved = page.waitForResponse(r => r.url().endsWith('/settings/value') && r.request().method() === 'PATCH');
    // A closing popover can still expose its options during the transition.
    const label = catalog.items[key].options.ko[value];
    const list = page.getByRole('listbox', { name: await picker.getAttribute('aria-label'), exact: true });
    await list.and(page.locator('[data-open=true]')).getByRole('option', { name: label, exact: true }).click();
    const response = await saved;
    const body = response.request().postDataJSON();
    assert.deepEqual([body.name, body.value], [key, value]);
    assert.ok(response.ok());
    await page.getByText(copy.ko.saved, { exact: true }).waitFor();
    const current = await api('settings/snapshot');
    assert.equal(current.values[key], value);
    await picker.getByText(label, { exact: true }).waitFor();
  }
  await inspect(page, 'navigation-display');
  await page.goBack();
  await page.locator('main a[href="/system/diagnostics"]').click();
  await page.locator('main a[href="' + target + '"]').click();
  const section = page.locator('[data-mapbox-key=secret]');
  const input = section.locator('input');
  const check = section.locator('.mapbox-check');
  const save = section.locator('.mapbox-save');
  const remove = section.locator('.mapbox-delete');
  const message = text => section.getByText(text, { exact: true }).waitFor();
  await input.waitFor();
  assert.ok(await check.isDisabled());
  await input.fill('pk.wrong-key');
  assert.ok(await save.isDisabled());
  assert.ok(await check.isDisabled());
  await input.fill(example);
  await check.click();
  await message(t.format_only);
  await inspect(page, 'mapbox-compact');
  await save.click();
  await message(t.saved);
  assert.equal(await input.inputValue(), '');
  const { secret } = await api(keys);
  assert.ok(secret.configured && !secret.masked.includes('credential'));
  assert.ok(!(await page.content()).includes(example));
  await check.click();
  await message(t.format_only);

  // Simulate another tab changing only one key before this tab confirms a delete.
  const newer = await api(keys, 'PATCH', { key: 'secret', expected: secret.revision, token: example + '-new' });
  await remove.click();
  const dialog = page.getByRole('dialog');
  await dialog.waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  assert.equal((await api(keys)).secret.revision, newer.revision);
  async function confirm() {
    await remove.click();
    await dialog.locator('.cw-btn--danger').click();
    await dialog.waitFor({ state: 'hidden' });
  }
  await confirm();
  await message(t.conflict);
  assert.equal((await api(keys)).secret.revision, newer.revision);
  await page.setViewportSize({ width: 1280, height: 800 });
  await page.emulateMedia({ colorScheme: 'dark', reducedMotion: 'reduce' });
  await page.locator('html[data-theme="dark"]').waitFor();
  await inspect(page, 'mapbox-wide');
  await confirm();
  await message(t.removed);
  assert.ok(!(await api(keys)).secret.configured);
  await page.locator('.cw-page-back[href="/system/diagnostics"]').click();
  await page.locator('main a[href="' + target + '"]:focus').waitFor();
}
