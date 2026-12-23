import assert from 'node:assert/strict';
import { profileLabels } from '../apps/web/src/device/settings/profileLabels.ts';
import { optionLabels } from '../apps/web/src/device/settings/profileOptionLabels.ts';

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
  const index = () => ({
    revision: String(revision), limit: 40, name_limit: 40, can_manage: true,
    profiles: [
      { id: '__default', name: '', updated_at: '', matches: false },
      { id: 'night', name: 'Night', updated_at: '2026-01-01T00:00:00Z', matches: false, git },
      { id: 'local', name: 'Local', updated_at: '', matches: false,
        git: { branch: 'local-only', repository: 'https://github.com@example.invalid/demo/project' } },
    ],
  });
  const path = '/api/v1/settings/profiles';
  return {
    features: ['setting_profiles', 'manage_setting_profile', 'preview_setting_profile', 'apply_setting_profile'],
    current, attempts, light, volume,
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
      if (dropReply) return route.abort();
      return route.fulfill({ json: { applied: [volume], failed: [], incomplete: false } });
    },
  };
}

export async function checkProfiles(page, trial, labels, accessibility) {
  const locale = await page.locator('html').getAttribute('lang');
  const p = profileLabels[locale];
  const options = optionLabels[locale];
  const dialog = page.locator('dialog[open]');
  const button = name => dialog.getByRole('button', { name, exact: true });
  const launcher = page.getByRole('button', { name: labels.profile, exact: true });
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
  await action(p.edit);
  await dialog.getByRole('searchbox').fill(trial.light);
  await dialog.locator('.cw-number-field__btn').first().click();
  await accessibility();
  const before = trial.current();
  await button(options.save).click();
  await menu('night').waitFor();
  assert.deepEqual(trial.current(), before);
  await action(p.apply);
  await button(options.apply).waitFor();
  const boxes = dialog.getByRole('checkbox');
  assert.equal(await boxes.count(), 3);
  await dialog.locator('.cw-checkbox').first().click();
  assert.ok(await button(options.apply).isDisabled());
  await dialog.locator('.cw-checkbox').first().click();
  await accessibility();
  await button(options.apply).click();
  await dialog.getByText(options.failed, { exact: false }).waitFor();
  assert.equal(await boxes.count(), 2);
  await button(options.apply).click();
  await boxes.first().waitFor({ state: 'hidden' });
  await dialog.locator('[role=status]').filter({ hasText: options.applied }).waitFor();
  assert.deepEqual(trial.attempts, [[trial.light, trial.volume], [trial.volume]]);
  await page.goBack();
  await menu('night').waitFor();
  if (page.viewportSize().width === 320) {
    trial.loseReply();
    await action(p.apply);
    await button(options.apply).click();
    await dialog.getByText(p.unknown).waitFor();
    await button(labels.refresh).click();
    await menu('night').waitFor();
    await action(p.apply);
    await dialog.getByText(options.same).waitFor();
    assert.equal(trial.attempts.length, 3, 'lost reply must not replay an apply');
    await button(p.back).click();
    await menu('night').waitFor();
  }
  await page.goBack();
  await dialog.waitFor({ state: 'hidden' });
  await page.locator('main .cw-page-head__control:focus').waitFor();
}
