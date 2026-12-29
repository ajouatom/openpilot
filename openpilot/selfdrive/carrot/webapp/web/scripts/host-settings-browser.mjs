import assert from 'node:assert/strict';

// Both tabs start on the same list, after the earlier conflict refreshed each to 38%.
export async function checkInlineSettings(first, second, save, name) {
  const row = page => page.locator('main [data-setting="' + name + '"]');
  const link = page => row(page).locator('.setting-row__main');
  const back = page => page.locator('main .cw-page-back');
  const field = page => row(page).locator('.setting-row__control');
  const readout = page => field(page).locator('.cw-number-field__readout');
  await Promise.all([first, second].map(async page => {
    assert.equal(await readout(page).innerText(), '38');
    assert.equal(await row(page).locator('button.setting-row__favorite').getAttribute('aria-pressed'), 'true');
  }));
  await back(second).click();
  const favorites = '/settings?group=__favorites';
  await second.locator('main [data-group="' + favorites + '"]').click();
  await second.waitForURL(favorites);

  const winner = await save(first, 'increase', 39, 200, 39);
  assert.notEqual(winner.before, winner.after);
  assert.deepEqual(await save(second, 'decrease', 37, 409, 39), winner);
  const restored = await save(second, 'decrease', 38, 200, 38);
  assert.equal(restored.before, winner.after);
  await link(second).click();
  await second.locator('dialog[open] dd').first().filter({ hasText: '38%' }).waitFor();
  await second.keyboard.press('Escape');
  await second.waitForURL(favorites);
  await link(second).and(second.locator(':focus')).waitFor();
  assert.equal(await readout(second).innerText(), '38');
  console.log('Host browser passed: one-tap group and favorites edits, conflict and return');
}
