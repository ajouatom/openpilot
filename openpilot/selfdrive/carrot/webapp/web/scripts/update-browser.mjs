import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/update/labels.ts';
import { policyLabels } from '../apps/web/src/device/update/policy-labels.ts';
import { checkRemotes, remoteTrial } from './remote-browser.mjs';

const history = [
  { hash: 'a21bd405'.repeat(5), message: 'Improve camera preview', committed_at: '2026-12-18T00:15:00+09:00' },
  { hash: 'f37c82ba'.repeat(5), message: 'Fix camera focus', committed_at: '2026-12-17T13:22:00+09:00' },
  { hash: 'bc4392d3'.repeat(5), message: 'Add status labels', committed_at: '2026-12-17T09:15:00+09:00' },
];
const changes = ['Update icons', 'Improve search', 'Fix display scale', 'Remember scroll position', 'Refresh navigation']
  .map((message, i) => ({ hash: ('ae8b61c' + i).repeat(5), message, committed_at: '2026-12-19T12:00:00+09:00' }));
const upstream = 'origin/system-trial';
const other = 'origin/feature/long-branch-name-for-small-screen-layout';
const feature = other.slice('origin/'.length);
const archive = [
  ...changes,
  ...history,
  ...Array.from({ length: 200 }, (_, i) => ({
    hash: (i + 1).toString(16).padStart(8, '0').repeat(5), message: 'Maintenance ' + i, committed_at: '2026-11-20T01:00:00+09:00',
  })),
  { hash: '3acb2814'.repeat(5), message: 'Original dashboard layout', committed_at: '2025-09-04T00:05:00+09:00' },
  { hash: 'ad123456'.repeat(5), message: 'Original dashboard icons', committed_at: '2025-09-03T22:10:00+09:00' },
];
const old = archive.at(-2);
const path = '/api/v1/system/update';

export function updateTrial() {
  const local = new Map([['system-trial', history[0].hash]]);
  const keys = new Set();
  let head = history[0].hash;
  let branch = 'system-trial';
  const commits = () => archive.slice(archive.findIndex(item => item.hash === head));
  let generation = 0;
  const cursor = offset => generation.toString(16).padStart(32, '0') + offset.toString(16).padStart(32, '0');
  let afterChange = false;
  return {
    remotes: remoteTrial(),
    policy: { auto_update_git_pull: false, auto_update_reboot: 'off' }, policyReads: 0,
    features: ['update_status', 'check_update'], checks: 0, outcome: 'available',
    actions: [], searches: [], policyWrites: [], reads: 0, legacyPages: false, conflict: false,
    async respond(route, pathname) {
      const request = route.request();
      assert.equal(new URL(request.url()).search, afterChange && pathname === path ? '?after_change=true' : '');
      if (pathname === path + '/remotes') {
        assert.ok(this.features.includes('update_remotes'));
        return this.remotes.respond(route, this.features, () => { afterChange = true; }, () => { this.outcome = 'incomplete'; });
      }
      if (pathname === path + '/branches') {
        assert.ok(this.features.includes('remote_branches'));
        return this.remotes.branches(route);
      }
      if (pathname === path + '/policy') {
        assert.ok(this.features.includes('update_policy'));
        if (request.method() === 'GET') {
          this.policyReads++;
          return route.fulfill({ json: this.policy });
        }
        assert.equal(request.method(), 'PATCH');
        assert.ok(this.features.includes('save_update_policy'));
        const body = request.postDataJSON();
        this.policyWrites.push(body);
        if (this.failSave) return route.fulfill({ status: 503 });
        const [[field, { expected, value }]] = Object.entries(body);
        assert.deepEqual(body, { [field]: { expected, value } });
        if (this.policy[field] !== expected) return route.fulfill({ status: 409 });
        this.policy[field] = value;
        return route.fulfill({ json: this.policy });
      }
      assert.equal(request.method(), pathname === path ? 'GET' : 'POST');
      if (pathname === path + '/history') {
        assert.ok(this.features.includes('commit_history'));
        const body = request.postDataJSON();
        const { query, date, offset } = body;
        if (!offset) generation++;
        assert.deepEqual(body, { head, query, date, offset,
          ...(offset && !this.legacyPages && { cursor: cursor(offset) }) });
        this.searches.push({ ...body, reads: this.reads });
        if (offset && this.conflict) {
          this.conflict = false;
          return route.fulfill({ status: 409, json: { code: 'CONFLICT' } });
        }
        // Offsets count log entries, including those skipped by the filter.
        const log = commits();
        const matches = log.flatMap((item, i) => i >= offset && item.committed_at.startsWith(date)
          && (item.message.toLowerCase().includes(query.toLowerCase()) || item.hash.includes(query)) ? [i] : []);
        const next = matches[50] ?? null;
        return route.fulfill({ json: {
          commits: matches.slice(0, 50).map(i => log[i]), next_offset: next,
          ...(!this.legacyPages && next != null && { next_cursor: cursor(next) }),
          shallow: false,
        } });
      }
      if (pathname === path + '/apply') {
        assert.ok(this.features.includes('apply_update'));
        const { key, ...body } = request.postDataJSON();
        assert.match(key, /^[a-f0-9]{16}$/);
        assert.ok(!keys.has(key), 'each confirmed action needs a fresh key');
        keys.add(key);
        const { action, target, name, outcome, hold, loseReply, wrongBranch, install_record, job_receipt } = this.expected;
        assert.deepEqual({ name: null, branch: null, ...body }, { action, head, branch, target, name });
        this.actions.push(action);
        await hold;
        if (outcome === 'applied') {
          head = target;
          branch = wrongBranch ? 'unexpected' : { install: branch, switch: name?.slice(name.indexOf('/') + 1), restore: null, resume: name }[action];
          if (branch) local.set(branch, head);
          this.outcome = branch ? 'current' : 'detached';
          afterChange = !!(loseReply || wrongBranch);
          if (loseReply) return route.abort('connectionreset');
        }
        return route.fulfill({ json: { outcome, head, branch, job_id: null, install_record, job_receipt } });
      }
      const check = pathname === path + '/check';
      if (!check) {
        assert.equal(pathname, path);
        this.reads++;
        afterChange = false;
      }
      assert.equal(request.postData(), null);
      if (check) this.checks++;
      if (this.outcome === 'error') return route.fulfill({ status: 503 });
      const available = this.outcome === 'available' || this.outcome === 'diverged';
      const preview = available ? changes.slice(check ? 0 : 1) : [];
      const target = preview[0]?.hash ?? head;
      const unknown = this.outcome === 'offline' || this.outcome === 'incomplete' || !branch;
      const full = this.features.includes('apply_update');
      const version = head === changes[0].hash ? '0.10.3' : '0.10.2';
      return route.fulfill({ json: {
        state: this.outcome, branch, upstream: branch ? 'origin/' + branch : null, head, target: unknown ? null : target,
        version, target_version: unknown ? null : available ? '0.10.3' : version, checked_at: check ? 1797724800 : null,
        pending_count: unknown ? null : preview.length, changes: preview, history: full ? [] : history, shallow: false,
        branches: this.outcome === 'incomplete' ? [] : [{ name: upstream, hash: available ? target : local.get('system-trial') }, { name: other, hash: history[1].hash }],
        local_branches: full ? Array.from(local, ([name, hash]) => ({ name, hash })) : undefined,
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

export async function checkUpdate(page, base, trial, runtime, checkAccessibility) {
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
  const menu = page.locator('main a[href="/system/update"]');
  await menu.getByText(t.pending(4)).waitFor();
  const notice = page.locator('.notification-center__update');
  await page.locator('.app-notifications').click();
  await notice.getByText(t.pending(4)).waitFor();
  await layout('update-notice');
  await notice.click();
  await state('available');
  await page.goBack();
  await notice.and(page.locator(':focus')).waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await menu.click();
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
  const running = panel.locator('[data-version="running"]');
  await running.filter({ hasText: runtime.snapshot.software.commit.slice(0, 9) }).waitFor();
  await panel.locator('.device-update__mismatch').waitFor();
  const caps = await (await page.request.get(base + '/api/v1/capabilities')).json();
  assert.equal(await panel.locator('[data-version="build"]').innerText(), caps.server_build_id);
  assert.equal(await panel.locator('.device-update__install, .device-update__policy').count(), 0);
  assert.equal(await check.innerText(), t.check);
  await check.click();
  await badge.filter({ hasText: '5' }).waitFor();
  const candidate = panel.locator('[data-version="remote"]');
  assert.equal(await candidate.getAttribute('title'), changes[0].hash);
  assert.ok((await candidate.innerText()).includes(changes[0].hash.slice(0, 9)));
  assert.equal(await system.getAttribute('aria-description'), t.pending(5));
  assert.equal(await panel.locator('.device-update__pending').innerText(), t.pending(5));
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
  await commits.click();
  assert.equal(await query.inputValue(), history[0].hash.slice(0, 7));
  await dates.filter({ hasText: '2026-12-18' }).waitFor();
  await back(commits);
  assert.equal(trial.checks, 1);

  for (const outcome of ['diverged', 'offline', 'error', 'current']) {
    trial.outcome = outcome;
    await check.click();
    await state(outcome);
    if (outcome !== 'current') await panel.getByText(t[outcome]).waitFor();
    assert.equal(await badge.getAttribute('data-visible'), 'false');
    assert.equal(await panel.locator('.device-update__install, .device-update__pending').count(), 0);
    if (outcome === 'diverged') {
      await panel.getByText(t.changes(changes.length)).waitFor();
      await page.locator('.app-notifications').click();
      await dialog.waitFor();
      assert.equal(await notice.count(), 0);
      await page.keyboard.press('Escape');
      await dialog.waitFor({ state: 'hidden' });
    }
    if (outcome === 'error') {
      assert.equal(await panel.locator('[data-version="checkout"][title], [data-version="remote"][title]').count(), 0);
      await running.filter({ hasText: runtime.snapshot.software.version }).waitFor();
    }
  }
  assert.equal(trial.checks, 5);
  assert.equal(await badge.getAttribute('data-visible'), 'false');
  trial.features.push('apply_update', 'commit_history', 'update_policy', 'save_update_policy');
  trial.outcome = 'available';
  runtime.unavailable = width === 320;
  await page.reload();
  await state('available');
  if (runtime.unavailable) {
    const retry = panel.locator('.device-update__system-retry');
    await retry.waitFor();
    assert.equal(await panel.locator('.device-update__mismatch').count(), 0);
    runtime.unavailable = false;
    await retry.tap();
    await running.and(page.locator(':focus')).waitFor();
    await panel.locator('.device-update__mismatch').waitFor();
  }
  const activate = button => width === 320 ? button.tap() : button.and(page.locator(':enabled, a[href]')).press('Enter');
  await checkPolicy(page, trial, activate, layout);
  await checkActions(page, trial, t, activate, layout);
  await checkRemotes(page, trial, activate, layout);
  await page.locator('.cw-page-back[href="/system/update"]').click();
  await page.waitForURL(base + '/system/update');
  assert.equal(await panel.locator('.device-update__remotes').count(), 0);
  assert.equal(await badge.getAttribute('data-visible'), 'false');
  if (width === 320) {
    trial.features = trial.features.filter(feature => feature !== 'save_update_policy');
    await page.reload();
    const policy = page.locator('.device-update__policy');
    await policy.locator('[data-value="park"]:disabled').waitFor();
    assert.ok(await policy.getByRole('switch').isDisabled());
  }
  await page.locator('.cw-page-back[href="/system"]').click();
  await page.waitForURL(base + '/system');
}

async function checkPolicy(page, trial, activate, layout) {
  const t = policyLabels[await page.locator('html').getAttribute('lang')];
  const policy = page.locator('.device-update__policy');
  const pull = policy.getByRole('switch', { name: t.pull });
  const reboot = policy.getByRole('combobox', { name: t.reboot });
  const retry = policy.locator('.device-update__policy-retry');
  const focused = control => control.and(page.locator(':focus')).waitFor();
  await policy.locator('[data-value="off"]:enabled').waitFor();
  const reads = trial.policyReads;
  // Another tab changes the other field before each save.
  trial.policy.auto_update_reboot = 'park';
  await activate(pull);
  await policy.getByText(t.saved).waitFor();
  await focused(pull);
  assert.equal(await pull.getAttribute('aria-checked'), 'true');
  await policy.locator('[data-value="park"]:enabled').waitFor();
  trial.policy.auto_update_git_pull = false;
  await reboot.press('Enter');
  await reboot.press('ArrowDown');
  await reboot.press('Enter');
  await policy.locator('[data-value="disengaged"]:enabled').waitFor();
  await focused(reboot);
  assert.equal(await pull.getAttribute('aria-checked'), 'false');
  assert.equal(trial.policyReads, reads);
  await layout('update-policy');

  trial.policy.auto_update_reboot = 'park';
  await activate(reboot);
  await activate(policy.getByRole('option', { name: t.off }));
  await policy.getByRole('status').filter({ hasText: t.conflict }).waitFor();
  await policy.locator('[data-value="park"]:enabled').waitFor();
  await focused(reboot);
  assert.equal(trial.policyReads, reads + 1);
  await layout('update-policy-conflict');

  trial.failSave = true;
  await activate(reboot);
  await activate(policy.getByRole('option', { name: t.disengaged }));
  await policy.getByRole('alert').filter({ hasText: t.saveError }).waitFor();
  await focused(retry);
  assert.equal(await policy.locator('button:enabled:not(.device-update__policy-retry)').count(), 0);
  await layout('update-policy-error');
  trial.failSave = false;
  await activate(retry);
  await policy.locator('[data-value="park"]:enabled').waitFor();
  await focused(reboot);
  assert.equal(await pull.getAttribute('aria-checked'), 'false');
  assert.equal(trial.policyReads, reads + 2);
  assert.deepEqual(trial.policyWrites, [
    { auto_update_git_pull: { expected: false, value: true } },
    { auto_update_reboot: { expected: 'park', value: 'disengaged' } },
    { auto_update_reboot: { expected: 'disengaged', value: 'off' } },
    { auto_update_reboot: { expected: 'park', value: 'disengaged' } },
  ]);
}

async function checkActions(page, trial, t, activate, layout) {
  const panel = page.locator('.device-update');
  const confirm = page.locator('dialog.device-update__confirm');
  const cancel = confirm.locator('.device-update__cancel');
  const submit = confirm.locator('.device-update__submit');
  const review = async (action, target) => {
    await cancel.and(page.locator(':focus')).waitFor();
    await confirm.getByText(t.confirm[action]).waitFor();
    await confirm.locator('[title="' + target + '"]').waitFor();
  };
  const outcome = async (value, ...warnings) => {
    const status = page.locator('.device-update[data-outcome="' + value + '"] .device-update__summary [role=status]');
    await status.getByText(t.result[value]).waitFor();
    for (const text of [t.installRecordFailed, t.jobReceiptFailed]) {
      assert.equal(await status.getByText(text, { exact: true }).count(), Number(warnings.includes(text)), text);
    }
  };
  const installed = hash => panel.locator('[data-version="checkout"][title="' + hash + '"]')
    .filter({ hasText: hash.slice(0, 9) }).waitFor();
  const apply = async (opener, action, name, target, options = {}) => {
    await activate(opener);
    await review(options.local ? 'local' : action, target);
    if (options.local) {
      assert.equal(await submit.innerText(), t.switch);
      await layout('update-local-confirm');
    }
    trial.expected = { action, name, target, outcome: 'applied', ...options };
    await activate(submit);
    await confirm.waitFor({ state: 'hidden' });
    await installed(target);
    await outcome(options.loseReply || options.wrongBranch ? 'unknown' : 'applied');
  };
  const check = panel.locator('.device-update__check');
  const install = panel.locator('.device-update__install');
  await activate(check);
  await activate(install);
  await review('install', changes[0].hash);
  await layout('update-confirm');
  if (page.viewportSize().width === 320) {
    // The checkout can change elsewhere while this confirmation is in the background.
    trial.outcome = 'current';
    await page.evaluate(() => document.dispatchEvent(new Event('visibilitychange')));
    await confirm.getByRole('alert').filter({ hasText: t.result.conflict }).waitFor();
    assert.ok(await submit.isDisabled());
    trial.outcome = 'available';
  }
  await page.keyboard.press('Enter');
  await confirm.waitFor({ state: 'hidden' });
  assert.deepEqual(trial.actions, []);
  if (page.viewportSize().width === 320) await activate(check);
  trial.expected = { action: 'install', name: upstream, target: changes[0].hash, outcome: 'dirty',
    install_record: 'not_required', job_receipt: 'failed' };
  await activate(install);
  await activate(submit);
  await outcome('dirty', t.jobReceiptFailed);
  await installed(history[0].hash);
  await layout('update-dirty');

  // Hold the request until the browser actually shows pending state.
  const gate = Promise.withResolvers();
  const bothFailed = page.viewportSize().width === 320;
  trial.expected = { ...trial.expected, outcome: 'applied', hold: gate.promise,
    install_record: 'failed', job_receipt: bothFailed ? 'failed' : 'saved' };
  await activate(check);
  await activate(install);
  await activate(submit);
  try {
    await outcome('applying');
    assert.ok(await check.isDisabled());
    await installed(history[0].hash);
    await layout('update-applying');
    await activate(panel.locator('.device-update__history'));
    const during = page.getByRole('dialog');
    await during.getByText(history[0].message, { exact: true }).waitFor();
    assert.ok(await during.locator('.device-update__restore').first().isDisabled());
    assert.equal(trial.searches.at(-1).head, history[0].hash);
  } finally {
    gate.resolve();
  }
  await page.getByRole('dialog').getByText(changes[0].message, { exact: true }).waitFor();
  assert.equal(trial.searches.at(-1).head, changes[0].hash);
  await page.keyboard.press('Escape');
  await page.getByRole('dialog').waitFor({ state: 'hidden' });
  await outcome('applied', t.installRecordFailed, ...(bothFailed ? [t.jobReceiptFailed] : []));
  await installed(changes[0].hash);
  await layout('update-applied');

  const openGit = async () => {
    // Both routes share the browse buttons. Wait for the new view and its
    // navigation focus before sending Enter, including on the first visit.
    await activate(page.locator('main a[href="/system/update/git"]'));
    await page.locator('#main-content:focus .cw-page-back[href="/system/update"]').waitFor();
  };
  await openGit();
  const branches = panel.locator('.device-update__branches');
  const rows = page.getByRole('dialog').locator('.device-update__branch');
  await activate(branches);
  await rows.filter({ hasText: other }).waitFor();
  await layout('update-switch');
  await apply(rows.filter({ hasText: other }).locator('.device-update__switch'), 'switch', other, history[1].hash);
  // Both branches now exist on the device. Switch locally in both directions
  // without refreshing the remote or treating a local name as an upstream.
  const checks = trial.checks;
  for (const [name, target] of [['system-trial', changes[0].hash], [feature, history[1].hash]]) {
    await activate(branches);
    const button = rows.getByRole('button', { name: t.switch + ' · ' + name, exact: true });
    await button.waitFor();
    assert.equal(await rows.locator('.device-update__resume').count(), 1);
    await apply(button, 'resume', name, target, { local: true });
  }
  assert.equal(trial.checks, checks);
  trial.legacyPages = page.viewportSize().width === 844;
  const beforeSwitch = trial.searches.length;
  await activate(panel.locator('.device-update__history'));
  const dialog = page.getByRole('dialog');
  const entries = dialog.locator('.maintenance-commit');
  const query = dialog.locator('.maintenance-history__fields input[type=search]');
  const date = dialog.locator('.maintenance-history__fields input[type=date]');
  const more = dialog.locator('.maintenance-history__more');
  await more.waitFor();
  const first = trial.searches.at(-1);
  assert.equal(first.offset, 0);
  assert.equal(await entries.count(), 50);
  trial.conflict = true;
  await activate(more);
  const retry = dialog.locator('.maintenance-history__retry');
  await retry.waitFor();
  assert.equal(await entries.count(), 0);
  assert.equal(trial.reads, first.reads);
  await activate(retry);
  await more.waitFor();
  assert.deepEqual(trial.searches.at(-1), { ...first, reads: first.reads + 1 });
  assert.equal(await entries.count(), 50);
  await activate(more);
  await entries.nth(50).waitFor();
  assert.equal(await entries.count(), 100);
  assert.deepEqual(trial.searches.slice(beforeSwitch).map(search => search.offset), [0, 50, 0, 50]);
  if (!trial.legacyPages) {
    assert.notEqual(trial.searches.at(-3).cursor, trial.searches.at(-1).cursor);
    await query.fill('Maintenance');
    await date.fill('2026-11-20');
    await dialog.getByRole('status').filter({ hasText: t.shown(50) }).waitFor();
    await entries.getByText('Maintenance 49', { exact: true }).waitFor();
    await activate(more);
    await entries.getByText('Maintenance 99', { exact: true }).waitFor();
    assert.equal(trial.searches.at(-1).offset, 52);
    const scroller = dialog.locator('.cw-dialog__body');
    const top = await scroller.evaluate(async element => {
      element.scrollTop = Math.floor((element.scrollHeight - element.clientHeight) / 2);
      await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
      return element.scrollTop;
    });
    assert.ok(top > 0);
    const requests = trial.searches.length;
    await page.goBack();
    await dialog.waitFor({ state: 'hidden' });
    await page.locator('.cw-page-back[href="/system/update"]').click();
    await page.locator('main a[href="/system/update/git"]').waitFor();
    await activate(panel.locator('.device-update__history'));
    await entries.nth(99).waitFor({ state: 'attached' });
    assert.equal(await query.inputValue(), 'Maintenance');
    assert.equal(await date.inputValue(), '2026-11-20');
    await page.waitForFunction(top => Math.abs(document.querySelector('dialog[open] .cw-dialog__body').scrollTop - top) <= 1, top);
    assert.equal(trial.searches.length, requests);
    await activate(more);
    await entries.getByText('Maintenance 149', { exact: true }).waitFor();
    assert.equal(trial.searches.at(-1).offset, 102);
    await date.fill('');
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    await openGit();
    await activate(panel.locator('.device-update__history'));
  }
  await query.fill('dashboard');
  await entries.getByText(archive.at(-1).message).waitFor();
  assert.equal(await entries.count(), 2);
  await date.fill('2025-09-04');
  await entries.getByText(archive.at(-1).message).waitFor({ state: 'hidden' });
  await entries.getByText(old.message).waitFor();
  assert.deepEqual(trial.searches.at(-1), { head: history[1].hash, query: 'dashboard', date: '2025-09-04', offset: 0, reads: trial.reads });
  await layout('update-archive');
  await apply(entries.locator('.device-update__restore'), 'restore', null, old.hash);
  await page.locator('.device-update[data-state="detached"]').waitFor();
  await activate(panel.locator('.device-update__history'));
  await entries.getByText(old.message).waitFor();
  assert.equal(await query.inputValue(), '');
  assert.equal(await date.inputValue(), '');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await activate(branches);
  await rows.locator('.device-update__resume').first().waitFor();
  await layout('update-resume');
  // Even matching write and status replies cannot confirm a different branch at the requested hash.
  await apply(rows.filter({ hasText: feature }).locator('.device-update__resume'), 'resume', feature, history[1].hash,
    { loseReply: page.viewportSize().width === 320, wrongBranch: page.viewportSize().width === 844 });
  await page.locator('.device-update[data-state="current"]').waitFor();
  assert.deepEqual(trial.actions, ['install', 'install', 'switch', 'resume', 'resume', 'restore', 'resume']);
}
