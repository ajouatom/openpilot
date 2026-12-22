import assert from 'node:assert/strict';

// Both tabs start on the same detail, after the earlier conflict refreshed each to 42%.
export async function checkInlineSettings(first, second, api, save, name, labels) {
  const title = await first.locator('main .detail-heading').getAttribute('aria-label');
  const row = page => page.locator('main [data-setting="' + name + '"]');
  const link = page => row(page).locator('a.setting-row__main');
  const back = page => page.locator('main .cw-page-back');
  const field = page => row(page).locator('.setting-row__control');
  const action = (page, label) => field(page).getByRole('button', { name: label, exact: true });
  const adjust = (page, label) => action(page, title + ' · ' + label).click();
  const readout = page => field(page).locator('.cw-number-field__readout');
  await Promise.all([first, second].map(async page => {
    await back(page).click();
    await link(page).and(page.locator(':focus')).waitFor();
    assert.equal(await readout(page).innerText(), '42');
    assert.equal(await row(page).locator('button.setting-row__favorite').getAttribute('aria-pressed'), 'true');
  }));
  await back(second).click();
  const favorites = '/settings?group=__favorites';
  await second.locator('main a[href="' + favorites + '"]').click();
  await second.waitForURL(favorites);
  assert.equal(await link(second).getAttribute('href'), favorites + '&item=' + name);

  await adjust(first, labels.decrease);
  assert.equal(await readout(first).innerText(), '37');
  await action(first, labels.cancel).click();
  await action(first, labels.save).waitFor({ state: 'hidden' });
  assert.equal(await readout(first).innerText(), '42');
  await adjust(first, labels.increase);
  await adjust(second, labels.decrease);
  assert.equal(await readout(first).innerText(), '47');
  assert.equal(await readout(second).innerText(), '37');
  assert.equal((await api('settings/snapshot')).values[name], 42);

  const winner = await save(first, 47, 200, 47, row(first));
  assert.notEqual(winner.before, winner.after);
  assert.deepEqual(await save(second, 37, 409, 47, row(second)), winner);
  await adjust(second, labels.decrease);
  const restored = await save(second, 42, 200, 42, row(second));
  assert.equal(restored.before, winner.after);
  await link(second).click();
  await second.locator('main dd').first().filter({ hasText: '42%' }).waitFor();
  await back(second).click();
  await second.waitForURL(favorites);
  await link(second).and(second.locator(':focus')).waitFor();
  assert.equal(await readout(second).innerText(), '42');
  console.log('Host browser passed: inline group and favorites edits, cancellation, conflict and return');
}
