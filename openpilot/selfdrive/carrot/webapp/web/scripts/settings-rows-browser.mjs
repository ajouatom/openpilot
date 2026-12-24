import assert from 'node:assert/strict';
import { resolve } from 'node:path';

export async function checkSettingRows(page, base, trial, labels, checkAccessibility) {
  const group = '/settings/ATC?group=ATC_GENERAL';
  const favorites = '/settings?group=__favorites';
  const parent = 'AutoTurnControl';
  const child = 'AutoTurnControlRightLaneChange';
  const row = name => page.locator('main [data-setting="' + name + '"]');
  const dialog = page.locator('dialog[open]');
  const close = dialog.locator('.cw-dialog__head button').last();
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
  const value = number.locator('.cw-number-field__value');
  const saved = action => Promise.all([page.waitForResponse(base + '/api/v1/settings/value'), action]);
  await saved(plus.click());
  assert.equal(await value.innerText(), '4');
  const after = await plus.boundingBox();
  assert.ok(Math.abs(after.x - before.x) <= 1 && Math.abs(after.y - before.y) <= 1,
    'saving must not displace the stepper');
  await capture('settings-inline');
  await saved(number.locator('.cw-number-field__btn').first().click());
  assert.equal(await value.innerText(), '3');
  await saved(toggle.getByRole('switch', { checked: false }).click());
  await toggle.getByRole('switch', { checked: true }).waitFor();
  assert.equal(await value.innerText(), '3');
  assert.equal(page.url(), base + group);
  assert.deepEqual(trial.writes.slice(start), [['AutoTurnControlTurnEnd', 4], ['AutoTurnControlTurnEnd', 3], ['AutoTurnMapChange', 1]]);

  // Taps that arrive during a save are kept, and only the last value of a setting is sent after it.
  const slow = async route => {
    await new Promise(resolve => setTimeout(resolve, 1500));
    return route.fallback();
  };
  await page.route('**/api/v1/settings/value', slow);
  const sent = trial.writes.length;
  for (let i = 0; i < 4; i++) await plus.click();
  assert.equal(await value.innerText(), '7');
  await toggle.getByRole('switch').click();
  await toggle.getByRole('switch', { checked: false }).waitFor();
  while (trial.writes.length < sent + 3) await page.waitForResponse(base + '/api/v1/settings/value');
  assert.deepEqual(trial.writes.slice(sent), [['AutoTurnControlTurnEnd', 4], ['AutoTurnControlTurnEnd', 7], ['AutoTurnMapChange', 0]]);
  await page.unroute('**/api/v1/settings/value', slow);
  await page.reload();
  assert.equal(await value.innerText(), '7');
  assert.equal(await number.getByRole('alert').count(), 0);

  // A failed reading after a save keeps the page. The setting says that it is not confirmed.
  const snapshot = base + '/api/v1/settings/snapshot';
  const lost = route => route.abort();
  await page.route(snapshot, lost);
  await plus.click();
  await number.getByRole('alert').filter({ hasText: labels.unknown }).waitFor();
  assert.equal(await value.innerText(), '8');
  await page.unroute(snapshot, lost);
  // The next tap reads the device again instead of writing over an unconfirmed value.
  trial.outdated = true;
  await plus.click();
  await number.getByRole('alert').filter({ hasText: labels.conflict }).waitFor();
  assert.equal(await value.innerText(), '8');
  trial.outdated = false;
  await saved(number.locator('.cw-number-field__btn').first().click());
  await number.getByRole('alert').waitFor({ state: 'hidden' });
  assert.equal(await value.innerText(), '7');
  const writes = trial.writes.length;

  // The same child has two launchers. Back must find the one that opened it,
  // including when only the parent is starred.
  const childTitle = (await row(parent).locator('[data-setting="' + child + '"]').innerText()).split(' · ').slice(1).join(' · ');
  async function checkChildren(origin) {
    const childHref = origin + '&item=' + child;
    const direct = row(parent).locator('button.setting-row__detail-link[data-setting="' + child + '"]');
    const main = row(parent).locator('.setting-row__main');
    await direct.click();
    await page.waitForURL(base + childHref);
    // Only a setting without its own row brings its control along.
    await dialog.locator('.cw-number-field').waitFor();
    await capture('settings-child');
    await close.click();
    await page.waitForURL(base + origin);
    await focused(direct);
    await main.click();
    await page.waitForURL(base + origin + '&item=' + parent);
    assert.equal(await dialog.locator('.setting-control').count(), 0);
    // A linked setting takes over the window, so one step leaves it.
    await dialog.locator('.setting-dialog__links button').filter({ hasText: childTitle }).first().click();
    await page.waitForURL(base + childHref);
    await dialog.locator('.cw-number-field').waitFor();
    await page.goBack();
    await page.waitForURL(base + origin);
    await dialog.waitFor({ state: 'hidden' });
    await focused(main);
  }
  await checkChildren(group);
  const star = row(parent).locator('.setting-row__favorite');
  const starred = () => Promise.all([page.waitForResponse(base + '/api/v1/settings/favorites'), star.click()]);
  await starred();
  await star.and(page.locator('[aria-pressed=true]')).waitFor();
  await page.goto(base + '/settings');
  await page.locator('main [data-group="' + favorites + '"]').click();
  await star.waitFor();
  await capture('settings-favorites');
  await checkChildren(favorites);
  await starred();
  await page.getByText(labels.emptyFavorites).waitFor();

  // Search leads to the setting in its list, from another page and from the list itself.
  const search = async name => {
    await page.locator('.app-search').click();
    await dialog.locator('input').fill(name);
    await dialog.locator('a[data-reveal="' + name + '"]').click();
  };
  const shown = async target => {
    await target.and(page.locator('[data-flash]')).waitFor();
    await dialog.waitFor({ state: 'hidden' });
    await focused(target.and(page.locator('button')).or(target.locator('.setting-row__main')));
    assert.ok(await target.evaluate(node => {
      const box = node.getBoundingClientRect();
      return node.contains(document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2));
    }), 'the setting is hidden');
  };
  await page.goto(base + '/system');
  await search('CarrotCruiseDecel');
  await page.waitForURL(base + '/settings/DRIVING?group=CRUISE');
  await shown(row('CarrotCruiseDecel'));
  await row('CarrotCruiseDecel').evaluate(node => node.getAnimations().forEach(blink => {
    blink.pause();
    blink.currentTime = 300;
  }));
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'settings-found-' + page.viewportSize().width + '.png'),
  });
  await page.goBack();
  await page.waitForURL(base + '/system');
  await focused(page.locator('.app-search'));
  await page.goto(base + group);
  await row(parent).waitFor();
  await search(child);
  await shown(row(parent).locator('button.setting-row__detail-link[data-setting="' + child + '"]'));
  assert.equal(page.url(), base + group);

  await page.goto(base + '/settings/DRIVING?group=CRUISE');
  const late = row('CarrotCruiseDecel').locator('.setting-row__main');
  const scroll = () => late.evaluate(link => window.scrollY + link.closest('.cw-drill-pane--detail').scrollTop);
  await late.evaluate(async link => {
    await document.fonts.ready;
    link.scrollIntoView({ block: 'center', behavior: 'instant' });
  });
  const offset = await scroll();
  assert.ok(offset > page.viewportSize().height);
  await late.click();
  await dialog.locator('dd').first().waitFor();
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
      const link = document.querySelector('.setting-row__main:focus');
      if (!link) return false;
      const box = link.getBoundingClientRect();
      return link.contains(document.elementFromPoint(box.x + box.width / 2, box.y + box.height / 2));
    });
    await late.click();
    await dialog.locator('dd').first().waitFor();
    await page.setViewportSize(size);
    await close.click();
    await focused(late);
    await page.waitForURL(base + '/settings/DRIVING?group=CRUISE');
  }

  // With no earlier visit, closing still reaches the list the setting belongs to.
  await page.goto(base + group + '&item=' + child);
  await dialog.waitFor();
  await page.reload();
  await close.click();
  await page.waitForURL(base + group);
  await focused(row(parent).locator('button.setting-row__detail-link[data-setting="' + child + '"]'));
  assert.equal(trial.writes.length, writes, 'navigation and stars must not write setting values');
}
