import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/update/labels.ts';

const history = [
  { hash: 'a21bd405'.repeat(5), message: 'Improve camera preview', committed_at: '2026-12-18T00:15:00+09:00' },
  { hash: 'f37c82ba'.repeat(5), message: 'Fix camera focus', committed_at: '2026-12-17T13:22:00+09:00' },
  { hash: 'bc4392d3'.repeat(5), message: 'Add status labels', committed_at: '2026-12-17T09:15:00+09:00' },
];
const changes = ['Update icons', 'Improve search', 'Fix display scale', 'Remember scroll position', 'Refresh navigation']
  .map((message, i) => ({ hash: ('ae8b61c' + i).repeat(5), message, committed_at: '2026-12-19T12:00:00+09:00' }));
const upstream = 'origin/system-trial';
const other = 'origin/feature/long-branch-name-for-small-screen-layout';

export function updateTrial() {
  return {
    features: ['update_status', 'check_update'], checks: 0, outcome: 'available',
    respond(route, pathname) {
      const request = route.request();
      const check = pathname === '/api/v1/system/update/check';
      if (!check) assert.equal(pathname, '/api/v1/system/update');
      assert.equal(request.method(), check ? 'POST' : 'GET');
      assert.equal(new URL(request.url()).search, '');
      assert.equal(request.postData(), null);
      if (check) this.checks++;
      if (this.outcome === 'error') return route.fulfill({ status: 503 });
      const available = this.outcome === 'available';
      const preview = available ? changes.slice(check ? 0 : 1) : [];
      const target = preview[0]?.hash ?? history[0].hash;
      const offline = this.outcome === 'offline';
      return route.fulfill({ json: {
        state: this.outcome, branch: 'system-trial', upstream, head: history[0].hash, target: offline ? null : target,
        version: '0.10.2', target_version: offline ? null : available ? '0.10.3' : '0.10.2', checked_at: check ? 1797724800 : null,
        pending_count: offline ? null : preview.length, changes: preview, history, shallow: false,
        branches: [{ name: upstream, hash: target }, { name: other, hash: history[1].hash }],
      } });
    },
  };
}

export async function checkUnsupportedUpdate(page) {
  const t = labels[await page.locator('html').getAttribute('lang')];
  const panel = page.locator('.device-update[data-state="unsupported"]');
  await panel.getByText(t.unsupported).waitFor();
  assert.equal(await panel.locator('button').count(), 0);
  return panel.innerText();
}

export async function checkUpdate(page, base, trial, checkAccessibility) {
  const width = page.viewportSize().width;
  const t = labels[await page.locator('html').getAttribute('lang')];
  const panel = page.locator('.device-update');
  const state = name => page.locator('.device-update[data-state="' + name + '"]').waitFor();
  const system = page.locator('nav a[href="/system"]:visible');
  const badge = system.locator('.app-nav__count');
  const check = panel.locator('.device-update__check');
  const dialog = page.getByRole('dialog');
  const layout = async name => {
    await checkAccessibility();
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth ||
      [...document.querySelectorAll('dialog[open] .cw-dialog__body')].some(el => el.scrollWidth > el.clientWidth)), false, name);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + width + '.png'),
    });
  };
  await badge.filter({ hasText: '4' }).waitFor();
  await page.locator('main a[href="/system/update"]').click();
  await state('available');
  if (width === 320) {
    trial.outcome = 'error';
    await page.reload();
    await state('error');
    trial.outcome = 'available';
    await panel.locator('.device-update__retry').click();
    await state('available');
  }
  assert.equal(trial.checks, 0);
  assert.equal(await check.innerText(), t.check);
  await check.click();
  await badge.filter({ hasText: '5' }).waitFor();
  assert.equal(await system.getAttribute('aria-description'), t.pending(5));
  assert.equal(await check.innerText(), t.recheck);
  const expand = panel.locator('.maintenance-changes button[aria-expanded]');
  assert.equal(await expand.getAttribute('aria-expanded'), 'false');
  await expand.click();
  assert.equal(await expand.getAttribute('aria-expanded'), 'true');
  await panel.getByText(changes.at(-1).message).waitFor();
  assert.equal(await panel.locator('.maintenance-changes li').count(), changes.length);
  await layout('update');

  const back = async opener => {
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    await opener.and(page.locator(':focus')).waitFor();
    assert.equal(page.url(), base + '/system/update');
  };
  const branches = panel.locator('.device-update__branches');
  await branches.press('Enter');
  const rows = dialog.locator('.device-update__branch');
  await rows.filter({ hasText: upstream }).waitFor();
  await rows.filter({ hasText: other }).waitFor();
  assert.equal(await rows.locator('button, a').count(), 0);
  await layout('update-branches');
  await back(branches);

  const commits = panel.locator('.device-update__history');
  await commits.click();
  const results = dialog.locator('.maintenance-commit');
  const query = dialog.locator('.maintenance-history__fields input');
  const dates = dialog.getByRole('combobox');
  const first = results.locator('time').first();
  assert.equal(await first.getAttribute('datetime'), history[0].committed_at);
  assert.match(await first.innerText(), /00:15/);
  assert.equal(await results.locator('button, a').count(), 0);
  await layout('update-history');
  await query.fill('CAMERA');
  await results.getByText(history[2].message).waitFor({ state: 'hidden' });
  assert.equal(await results.count(), 2);
  await dates.click();
  await dialog.getByRole('option', { name: '2026-12-17' }).click();
  await results.getByText(history[1].message).waitFor();
  assert.equal(await results.count(), 1);
  await query.fill(history[0].hash.slice(0, 7));
  await results.waitFor({ state: 'detached' });
  await dates.click();
  await dialog.getByRole('option', { name: '2026-12-18' }).click();
  await results.getByText(history[0].message).waitFor();
  await back(commits);
  assert.equal(trial.checks, 1);

  for (const outcome of ['offline', 'error', 'current']) {
    trial.outcome = outcome;
    await check.click();
    await state(outcome);
    if (outcome !== 'current') await panel.getByText(t[outcome]).waitFor();
  }
  assert.equal(trial.checks, 4);
  assert.equal(await badge.getAttribute('data-visible'), 'false');
  await page.locator('.cw-page-back[href="/system"]').click();
  await page.waitForURL(base + '/system');
}
