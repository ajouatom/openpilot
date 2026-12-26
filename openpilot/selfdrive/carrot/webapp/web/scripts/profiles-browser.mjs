import assert from 'node:assert/strict';
import { profileLabels } from '../apps/web/src/device/settings/profileLabels.ts';

const git = {
  branch: 'feature/야간#1-long-branch-name-for-a-narrow-phone',
  commit: '0123456789abcdef0123456789abcdef01234567',
  repository: 'https://github.com/demo/project',
};

// Only used by the browser suite. The device entry imports no fixtures.
export function profileTrial(brightness) {
  const light = brightness.name;
  const volume = 'SoundVolumeAdjust';
  let sound = 20;
  let revision = 0;
  const attempts = [];
  let dropReply = false;
  const current = () => ({ [light]: brightness.value, [volume]: sound });
  const values = { [light]: 100, [volume]: 25 };
  let active = '__default';
  const same = () => Object.entries(values).every(([name, value]) => current()[name] === value);
  const index = () => ({
    revision: String(revision), limit: 40, name_limit: 40, can_manage: true,
    profiles: [
      { id: '__default', name: '', updated_at: '', matches: false, active: active === '__default' },
      { id: 'night', name: 'Night', updated_at: '2026-01-01T00:00:00Z', matches: same(), active: active === 'night', git },
      { id: 'local', name: 'Local', updated_at: '', matches: false, active: false,
        git: { branch: 'local-only', repository: 'https://github.com@example.invalid/demo/project' } },
    ],
  });
  const path = '/api/v1/settings/profiles';
  return {
    features: ['setting_profiles', 'manage_setting_profile', 'preview_setting_profile', 'apply_setting_profile'],
    current, attempts, light, volume,
    active: () => ({ id: active, name: active === 'night' ? 'Night' : '', matches: active === 'night' && same() }),
    loseReply() {
      dropReply = true;
      sound = 20;
    },
    respond(route, url) {
      const req = route.request();
      if (req.method() === 'GET') {
        if (url === path) return route.fulfill({ json: index() });
        assert.equal(url, path + '/night');
        return route.fulfill({ json: {
          revision: String(revision), id: 'night', name: 'Night', values, current: current(), skipped: 0,
        } });
      }
      const data = req.postDataJSON();
      assert.equal(data.expected_revision, String(revision++));
      assert.equal(data.id, 'night');
      if (url === path) {
        assert.equal(data.action, 'edit');
        assert.deepEqual(data.values, { [light]: 95 });
        Object.assign(values, data.values);
        return route.fulfill({ json: index() });
      }
      assert.equal(url, path + '/apply');
      attempts.push(data.keys);
      if (attempts.length === 1) {
        brightness.value = values[light];
        return route.fulfill({ status: 500, contentType: 'application/problem+json', json: {
          type: 'about:blank', title: 'Internal Server Error', status: 500, request_id: '23',
          code: 'PARTIAL_FAILURE', result: { applied: [light], failed: [volume], incomplete: false },
        } });
      }
      sound = values[volume];
      active = 'night';
      if (dropReply) return route.abort();
      return route.fulfill({ json: { applied: [volume], failed: [], incomplete: false, history_failed: true } });
    },
  };
}

export async function checkProfiles(page, trial, labels, accessibility) {
  const locale = await page.locator('html').getAttribute('lang');
  const p = profileLabels[locale];
  const dialog = page.locator('dialog[open]');
  const button = name => dialog.getByRole('button', { name, exact: true });
  const launcher = page.locator('main .cw-page-head__control');
  assert.equal((await launcher.innerText()).trim(), [labels.profile, p.defaultName, p.changed].join(' · '));
  const menu = id => dialog.locator('[data-profile="' + id + '"] button[aria-haspopup="menu"]');
  const action = async name => {
    await menu('night').click();
    await page.getByRole('menuitem', { name, exact: true }).click();
  };
  await launcher.click();
  await menu('night').waitFor();
  const links = dialog.getByRole('link');
  assert.equal(await links.count(), 2);
  const repo = 'https://github.com/demo/project/';
  for (const [kind, value, path] of [
    ['branch', git.branch, 'tree/feature/' + encodeURIComponent(git.branch.split('/')[1])],
    ['commit', git.commit.slice(0, 7), 'commit/' + git.commit],
  ]) {
    const link = dialog.getByRole('link', { name: p[kind] + ' ' + value + ' (' + p.newTab + ')', exact: true });
    assert.equal(await link.getAttribute('href'), repo + path);
    assert.equal(await link.getAttribute('target'), '_blank');
    assert.equal(await link.getAttribute('rel'), 'external noopener noreferrer');
    assert.equal(await link.getAttribute('referrerpolicy'), 'no-referrer');
  }
  assert.ok(await dialog.locator('[data-profile="local"]').getByText('local-only').isVisible());
  assert.ok(await dialog.locator('[data-profile="night"]').evaluate(row => row.scrollWidth <= row.clientWidth));
  await accessibility();
  await menu('__default').click();
  await page.getByRole('menuitem', { name: p.apply, exact: true }).waitFor();
  assert.equal(await page.getByRole('menuitem').count(), 1);
  await page.keyboard.press('Escape');
  // An edit is saved to the profile at once and never reaches the device.
  await action(p.edit);
  await page.waitForURL(/\/settings\?profile=night$/);
  await dialog.waitFor({ state: 'hidden' });
  const view = page.locator('.profile-view');
  const light = view.locator('[data-setting="' + trial.light + '"]');
  await light.waitFor();
  assert.equal(await view.locator('.setting-row').count(), 2);
  await view.getByRole('searchbox').fill(trial.light);
  await view.locator('[data-setting="' + trial.volume + '"]').waitFor({ state: 'hidden' });
  const before = trial.current();
  await Promise.all([page.waitForResponse(/settings\/profiles$/), light.locator('.cw-number-field__btn').first().click()]);
  await light.locator('.cw-number-field__value').filter({ hasText: '95' }).waitFor();
  await accessibility();
  assert.ok(await view.evaluate(el => ['.profile-view__toolbar > :first-child', '.settings-list'].every(part =>
    el.querySelector(part).getBoundingClientRect().right <= el.getBoundingClientRect().right + 1)), 'nothing may reach past the page');
  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false);
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: process.env.CARROT_SCREENSHOTS + '/settings-profile-' + page.viewportSize().width + '.png', animations: 'disabled',
  });
  // The setting's own window shows the profile value, not the device value.
  await light.locator('.setting-row__main').click();
  await dialog.locator('dd').first().filter({ hasText: '95%' }).waitFor();
  await page.goBack();
  await dialog.waitFor({ state: 'hidden' });
  await view.getByRole('button', { name: p.applyNow, exact: true }).waitFor();
  assert.deepEqual(trial.current(), before);
  await page.goBack();
  await page.waitForURL(/\/settings$/);
  await launcher.click();
  await menu('night').waitFor();

  const review = page.getByRole('dialog', { name: p.applyNow, exact: true });
  const press = name => review.getByRole('button', { name, exact: true });
  await action(p.apply);
  await press(p.apply).waitFor();
  const boxes = review.getByRole('checkbox');
  assert.equal(await boxes.count(), 3);
  await review.locator('.cw-checkbox').first().click();
  assert.ok(await press(p.apply).isDisabled());
  await review.locator('.cw-checkbox').first().click();
  await accessibility();
  await press(p.apply).click();
  await review.getByText(p.applyFailed.replace('{count}', '1'), { exact: false }).waitFor();
  assert.equal(await boxes.count(), 2);
  await press(p.retry).click();
  await boxes.first().waitFor({ state: 'hidden' });
  await review.locator('[role=status]').filter({ hasText: p.partial.replace('{count}', '2') }).waitFor();
  await review.getByRole('alert').filter({ hasText: p.historyFailed }).waitFor();
  assert.equal(await press(p.apply).count(), 0, 'history failure must not offer to replay applied values');
  assert.deepEqual(trial.attempts, [[trial.light, trial.volume], [trial.volume]]);
  await page.goBack();
  await review.waitFor({ state: 'hidden' });
  await dialog.locator('[data-profile="night"]').getByText(p.active, { exact: true }).waitFor();
  assert.equal((await launcher.innerText()).trim(), labels.profile + ' · Night');
  // Deleting asks first, and Back only leaves the question.
  await action(p.delete);
  await page.getByRole('dialog', { name: p.delete, exact: true }).getByText(p.confirmDelete.replace('{name}', 'Night')).waitFor();
  await page.goBack();
  await page.getByRole('dialog', { name: p.delete, exact: true }).waitFor({ state: 'hidden' });
  if (page.viewportSize().width === 320) {
    trial.loseReply();
    await button(p.add).waitFor();
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    await launcher.click();
    await action(p.apply);
    await press(p.apply).click();
    await review.getByText(p.unknown).waitFor();
    await press(labels.cancel).click();
    await button(labels.refresh).click();
    await dialog.locator('[data-profile="night"]').getByText(p.active, { exact: true }).waitFor();
    assert.equal(trial.attempts.length, 3, 'lost reply must not replay an apply');
  }
  await page.goBack();
  await dialog.waitFor({ state: 'hidden' });
  await page.locator('main .cw-page-head__control:focus').waitFor();
}
