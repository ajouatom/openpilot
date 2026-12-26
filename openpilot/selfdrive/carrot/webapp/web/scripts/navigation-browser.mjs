import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { profileLabels } from '../apps/web/src/device/settings/profileLabels.ts';
import { labels as stockLabels } from '../apps/web/src/device/stock/labels.ts';
import { labels as systemLabels } from '../apps/web/src/device/system/labels.ts';

export async function checkNavigation(page, base) {
  const update = page.locator('main a[href="/system/update"]');
  const git = page.locator('main a[href="/system/update/git"]');
  const back = page.locator('main .cw-page-back');
  const dialog = page.locator('dialog[open]');
  const system = page.locator('nav a[href="/system"]:visible');
  const browserBack = async path => {
    await page.goBack();
    await page.waitForURL(base + path);
  };
  const leaveGit = async path => {
    await page.waitForURL(base + '/system/update/git');
    await page.locator('.device-update__repository').waitFor();
    await back.click();
    await page.waitForURL(base + path);
  };

  // In-app returns consume the existing entry and restore its launcher.
  await page.goto(base + '/drive');
  await system.click();
  await page.waitForURL(base + '/system');
  await page.locator('#main-content:focus').waitFor();
  const locale = await page.locator('html').getAttribute('lang');
  await page.evaluate(() => {
    const { dataset } = document.documentElement;
    window.slides = [];
    new MutationObserver(() => { if (dataset.routeTransition) window.slides.push(dataset.routeTransition); })
      .observe(document.documentElement, { attributeFilter: ['data-route-transition'] });
  });
  await update.press('Enter');
  await page.waitForURL(base + '/system/update');
  await page.locator('#main-content:focus').waitFor();
  const gitTitle = await git.locator('.system-row__title').innerText();
  await git.press('Enter');
  await leaveGit('/system/update');
  await git.and(page.locator(':focus')).waitFor();
  await page.locator('.device-update__policy .preference-list').waitFor();
  // Each step slides on a phone, as in the settings. Nothing can be touched until it is over.
  await page.waitForFunction(() => !document.documentElement.dataset.routeTransition);
  assert.deepEqual(await page.evaluate(() => window.slides), page.viewportSize().width < 820 ? ['push', 'push', 'pop'] : []);
  assert.ok(await git.evaluate(async link => {
    await new Promise(resolve => requestAnimationFrame(resolve));
    const box = link.getBoundingClientRect();
    return link.contains(document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2));
  }), 'the focused launcher must be visible outside sticky bars');
  if (process.env.CARROT_SCREENSHOTS) {
    await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'back-' + page.viewportSize().width + '.png') });
  }
  await browserBack('/system');
  await update.and(page.locator(':focus')).waitFor();
  const stock = page.locator('main a[href="/system/device"]');
  const { dvGroup, dvLanguage, dvNetwork } = stockLabels[locale];
  await stock.click();
  const panel = page.locator('.stock-panel');
  await panel.getByRole('combobox', { name: dvLanguage, exact: true }).waitFor();
  await panel.getByRole('combobox', { name: dvGroup, exact: true }).click();
  await page.getByRole('option', { name: dvNetwork, exact: true }).click();
  await page.waitForURL(base + '/system/device?group=network');
  await back.click();
  await stock.and(page.locator(':focus')).waitFor();
  await browserBack('/drive');

  await page.locator('.app-search').click();
  await dialog.locator('input').fill(gitTitle);
  await dialog.locator('a[href="/system/update/git"]').click();
  await dialog.waitFor({ state: 'hidden' });
  // The header leads to the list above. Back still returns to the search that opened the screen.
  await leaveGit('/system/update');
  await browserBack('/system/update/git');
  await browserBack('/drive');
  await page.locator('.app-search:focus').waitFor();

  // Direct entries replace themselves with their parent. A further Back
  // must reach the previous document without reopening the detail or dialog.
  await page.goto(base + '/system/update/git');
  await leaveGit('/system/update');
  await git.waitFor();
  await browserBack('/drive');

  // A link to a settings window opens it over the list. The window has no address of its own.
  await page.goto(base + '/settings?profiles=1');
  const profiles = page.getByRole('dialog', { name: profileLabels[locale].title, exact: true });
  await profiles.locator('[data-profile="night"]').waitFor();
  assert.equal(page.url(), base + '/settings');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await page.waitForURL(base + '/settings');
  await browserBack('/drive');

  await page.goto(base + '/system?panel=info');
  const t = systemLabels[locale];
  const info = page.getByRole('dialog', { name: t.title, exact: true });
  await info.locator('[data-field="branch"]').waitFor();
  assert.equal(page.url(), base + '/system?panel=info');
  await info.locator('.cw-dialog__head').getByRole('button', { name: t.close, exact: true }).click();
  await dialog.waitFor({ state: 'hidden' });
  await page.waitForURL(base + '/system');
  await browserBack('/drive');

  await page.goto(base + '/navigation?from=system');
  await page.locator('nav a[href="/drive"][aria-current="page"]:visible').waitFor();
  assert.equal(await back.getAttribute('href'), '/system/diagnostics');
  await back.click();
  await page.waitForURL(base + '/system/diagnostics');
  await browserBack('/drive');
  await system.click();
  await page.waitForURL(base + '/system');

  // Back steps through the model tabs. The header leads past them, to the list.
  await page.locator('main a[href="/system/models"]').click();
  await page.waitForURL(base + '/system/models');
  await page.getByRole('tab', { name: 'eGPU' }).click();
  await page.waitForURL(base + '/system/models?panel=gpu');
  await page.getByRole('tab').first().click();
  await page.waitForURL(url => url.pathname === '/system/models' && url.searchParams.get('panel') !== 'gpu');
  await browserBack('/system/models?panel=gpu');
  assert.equal(await back.getAttribute('href'), '/system');
  await back.click();
  await page.waitForURL(base + '/system');
}
