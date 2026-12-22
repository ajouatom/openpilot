import assert from 'node:assert/strict';
import { resolve } from 'node:path';

export async function checkSettingRows(page, base, trial, labels, checkAccessibility) {
  const group = '/settings/ATC?group=ATC_GENERAL';
  const favorites = '/settings?group=__favorites';
  const parent = 'AutoTurnControl';
  const child = 'AutoTurnControlRightLaneChange';
  const row = name => page.locator('main [data-setting="' + name + '"]');
  const back = page.locator('main .cw-page-back');
  const focused = link => link.and(page.locator(':focus')).waitFor();
  const capture = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'), animations: 'disabled',
    });
  };

  await page.goto(base + group);
  const start = trial.writes.length;
  const number = row('AutoTurnControlTurnEnd');
  const toggle = row('AutoTurnMapChange');
  const plus = number.locator('.cw-number-field__btn').last();
  await plus.evaluate(async el => {
    await document.fonts.ready;
    el.scrollIntoView({ block: 'center', behavior: 'instant' });
  });
  const before = await plus.boundingBox();
  await plus.click();
  assert.equal(await number.locator('.device-settings__draft strong').innerText(), '4');
  const after = await plus.boundingBox();
  assert.ok(Math.abs(after.x - before.x) <= 1 && Math.abs(after.y - before.y) <= 1,
    'showing draft actions must not displace the stepper');
  await capture('settings-inline');
  await number.getByRole('button', { name: labels.cancel, exact: true }).click();
  assert.equal(await number.locator('.cw-number-field__value').innerText(), '3');
  assert.equal(await number.locator('.device-settings__draft').count(), 0);
  await plus.click();
  await toggle.getByRole('switch', { checked: false }).click();
  assert.equal(await toggle.locator('.device-settings__draft strong').innerText(), labels.on);
  assert.equal(trial.writes.length, start);
  await toggle.getByRole('button', { name: labels.save, exact: true }).click();
  await toggle.getByRole('status').filter({ hasText: labels.saved }).waitFor();
  await toggle.getByRole('switch', { checked: true }).waitFor();
  assert.equal(await number.locator('.device-settings__draft strong').innerText(), '4', 'unrelated save keeps the draft');
  await number.getByRole('button', { name: labels.cancel, exact: true }).click();
  assert.equal(page.url(), base + group);
  assert.deepEqual(trial.writes.slice(start), [['AutoTurnMapChange', 1]]);

  // The same child has two launchers. Back must find the one that opened it,
  // including when only the parent is starred.
  async function checkChildren(origin) {
    const childHref = origin + '&item=' + child;
    const direct = row(parent).locator('a.setting-row__detail-link[href="' + childHref + '"]');
    const main = row(parent).locator('a.setting-row__main');
    await direct.click();
    await page.waitForURL(base + childHref);
    await back.click();
    await page.waitForURL(base + origin);
    await focused(direct);
    await main.click();
    await page.waitForURL(base + origin + '&item=' + parent);
    const nested = page.locator('main a[href="' + childHref + '"]');
    await nested.click();
    await page.waitForURL(base + childHref);
    await page.goBack();
    await page.waitForURL(base + origin + '&item=' + parent);
    await focused(nested);
    await back.click();
    await page.waitForURL(base + origin);
    await focused(main);
  }
  await checkChildren(group);
  const star = row(parent).locator('.setting-row__favorite');
  await star.click();
  await star.and(page.locator('[aria-pressed=true]')).waitFor();
  await page.goto(base + '/settings');
  await page.locator('main a[href="' + favorites + '"]').click();
  await star.waitFor();
  await capture('settings-favorites');
  await checkChildren(favorites);
  await star.click();
  await page.getByText(labels.emptyFavorites).waitFor();

  // A search result can have exactly the same href as a visible row link.
  await page.goto(base + group);
  await row(parent).waitFor();
  await page.locator('.app-search').click();
  const dialog = page.locator('dialog[open]');
  await dialog.locator('input').fill(child);
  const result = group + '&item=' + child;
  await dialog.locator('a[href="' + result + '"]').click();
  await page.waitForURL(base + result);
  await page.goBack();
  await page.waitForURL(base + group);
  await focused(page.locator('.app-search'));
  await page.goForward();
  await page.waitForURL(base + result);
  await back.click();
  await page.waitForURL(base + group);
  await focused(page.locator('.app-search'));

  await page.goto(base + '/settings/DRIVING?group=CRUISE');
  const late = row('CarrotCruiseDecel').locator('a.setting-row__main');
  const scroll = () => late.evaluate(link => window.scrollY + link.closest('.cw-drill-pane--detail').scrollTop);
  await late.evaluate(async link => {
    await document.fonts.ready;
    link.scrollIntoView({ block: 'center', behavior: 'instant' });
  });
  const offset = await scroll();
  assert.ok(offset > page.viewportSize().height);
  await late.click();
  await page.locator('main dd').first().waitFor();
  await page.goBack();
  await focused(late);
  assert.ok(Math.abs(await scroll() - offset) <= 2, 'restore the original list position');
  assert.ok(await late.evaluate(link => {
    const box = link.getBoundingClientRect();
    return link.contains(document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2));
  }), 'restored row must be clear of sticky bars');
  const size = page.viewportSize();
  if (size.width < size.height) {
    // Changing layouts changes the scroll container. Keep the same row in view.
    await page.setViewportSize({ width: 932, height: 430 });
    await page.waitForFunction(() => {
      const link = document.querySelector('a.setting-row__main:focus');
      if (!link) return false;
      const box = link.getBoundingClientRect();
      return link.contains(document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2));
    });
    await late.click();
    await page.locator('main dd').first().waitFor();
    await page.setViewportSize(size);
    await back.click();
    await focused(late);
    await page.waitForURL(base + '/settings/DRIVING?group=CRUISE');
  }

  // With no earlier visit, the page's own back link follows the catalog hierarchy.
  await page.goto(base + group + '&item=' + child);
  await back.waitFor();
  await page.reload();
  await back.click();
  await page.waitForURL(base + group + '&item=' + parent);
  await focused(row(child).locator('a.setting-row__main'));
  assert.equal(trial.writes.length, start + 1, 'navigation and stars must not write setting values');
}
