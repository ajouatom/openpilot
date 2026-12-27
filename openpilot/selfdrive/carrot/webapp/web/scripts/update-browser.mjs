import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels as powerLabels } from '../apps/web/src/device/power/labels.ts';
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
const short = hash => hash.slice(0, 9);
const path = '/api/v1/system/update';

export function updateTrial() {
  const local = new Map([['system-trial', history[0].hash]]);
  const follows = new Map([['system-trial', upstream]]);
  const keys = new Set();
  let head = history[0].hash;
  let branch = 'system-trial';
  const commits = () => archive.slice(archive.findIndex(item => item.hash === head));
  let generation = 0;
  const cursor = offset => generation.toString(16).padStart(32, '0') + offset.toString(16).padStart(32, '0');
  let afterChange = false;
  // Branches of origin, as a fresh scan and the last report both list them.
  const published = target => [{ name: upstream, hash: target ?? local.get('system-trial') }, { name: other, hash: history[1].hash }];
  return {
    addLocal: (name, hash) => local.set(name, hash),
    remotes: remoteTrial(), worktree: { staged: 0, unstaged: 0 },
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
        return this.remotes.branches(route, published(this.outcome === 'available' ? changes[0].hash : undefined));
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
      if (pathname === path + '/worktree') {
        assert.ok(this.features.includes('update_worktree'));
        assert.equal(request.method(), 'GET');
        return this.worktree ? route.fulfill({ json: this.worktree }) : route.fulfill({ status: 503 });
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
        const { action, target, name, outcome, hold, loseReply, wrongBranch, install_record, job_receipt, keep = false, kept } = this.expected;
        assert.deepEqual({ name: null, branch: null, keep: false, ...body }, { action, head, branch, target, name, keep });
        this.actions.push(action);
        await hold;
        if (outcome === 'applied') {
          head = target;
          branch = wrongBranch ? 'unexpected' : { install: branch, switch: name?.slice(name.indexOf('/') + 1), restore: null, resume: name }[action];
          if (branch) local.set(branch, head);
          if (action === 'switch') follows.set(branch, name);
          this.outcome = branch ? 'current' : 'detached';
          afterChange = !!(loseReply || wrongBranch);
          if (loseReply) return route.abort('connectionreset');
        }
        return route.fulfill({ json: { outcome, head, branch, job_id: null, install_record, job_receipt, kept } });
      }
      const check = pathname === path + '/check';
      if (!check) {
        assert.equal(pathname, path);
        this.reads++;
        afterChange = false;
      }
      assert.equal(request.postData(), null);
      if (check) {
        this.checks++;
        await this.hold;
      }
      if (this.outcome === 'error') return route.fulfill({ status: 503 });
      const available = this.outcome === 'available' || this.outcome === 'diverged';
      const preview = available ? changes.slice(check ? 0 : 1) : [];
      const target = preview[0]?.hash ?? head;
      const unknown = this.outcome === 'offline' || this.outcome === 'incomplete' || !branch;
      const full = this.features.includes('apply_update');
      return route.fulfill({ json: {
        state: this.outcome, branch, upstream: branch ? follows.get(branch) ?? 'origin/' + branch : null, head, target: unknown ? null : target,
        blocked: this.blocked, local_commits: this.outcome === 'diverged' ? 1 : undefined,
        version: '0.10.2', target_version: unknown ? null : '0.10.2', checked_at: check ? 1797724800 : null,
        pending_count: unknown ? null : preview.length, changes: preview, history: full ? [] : history, shallow: false,
        branches: this.outcome === 'incomplete' ? [] : published(available ? target : undefined),
        local_branches: full ? Array.from(local, ([name, hash]) => ({ name, hash, upstream: follows.get(name) })) : undefined,
      } });
    },
  };
}

export async function checkUnsupportedUpdate(page) {
  const t = labels[await page.locator('html').getAttribute('lang')];
  const panel = page.locator('.device-update[data-state="unsupported"]');
  await panel.getByText(t.unsupported).waitFor();
  assert.ok(await panel.locator('.device-update__check').isDisabled());
  assert.equal(await panel.locator('button:enabled').count(), 0);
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
  await menu.getByText(t.pendingUpdate).waitFor();
  const notice = page.locator('dialog[open] [data-job-id="update"]');
  await page.locator('.app-notifications').click();
  await notice.locator('.notification-center__toggle').click();
  await notice.locator('.notification-result__changes strong').filter({ hasText: '4' }).waitFor();
  await layout('update-notice');
  await notice.locator('.notification-result__open').click();
  await state('available');
  await dialog.waitFor({ state: 'hidden' });
  await page.goBack();
  await menu.waitFor();
  await menu.click();
  await state('available');
  assert.equal(await panel.locator(':focus').count(), 0, 'loading never moves focus to an action');
  if (width === 320) {
    trial.outcome = 'error';
    await page.reload();
    await state('error');
    trial.outcome = 'available';
    // The check stays on screen after a failed read and starts over from there.
    await check.click();
    await state('available');
    assert.equal(trial.checks, 1);
    trial.checks = 0;
    await page.reload();
    await state('available');
  }
  assert.equal(trial.checks, 0);
  // The everyday page names commits only. Branches and builds are one step away.
  const release = panel.locator('.maintenance-release');
  const running = panel.locator('[data-version="running"]');
  // The last reading knows one commit less than the check that follows.
  await release.getByRole('heading', { name: t.nextCommit(short(changes[1].hash)) }).waitFor();
  await release.getByText(t.commit(short(history[0].hash)) + ' · ' + t.restart, { exact: true }).waitFor();
  assert.equal(await panel.locator('[data-version]').count(), 0);
  const git = panel.locator('a[href="/system/update/git"]');
  const openGit = async () => {
    await git.click();
    await panel.locator('.device-update__info > summary').click();
  };
  await openGit();
  await running.filter({ hasText: short(runtime.snapshot.software.commit) }).waitFor();
  await panel.locator('.device-update__mismatch').waitFor();
  const caps = await (await page.request.get(base + '/api/v1/capabilities')).json();
  assert.equal(await panel.locator('[data-version="build"]').innerText(), caps.server_build_id);
  await panel.locator('[data-version="checked"]').getByText(t.unchecked).waitFor();
  // The rows never move. Those this host cannot serve stay disabled.
  for (const key of ['repository', 'undo', 'reset']) assert.ok(await panel.locator('.device-update__' + key).isDisabled(), key);
  assert.ok(await panel.locator('.device-update__sync').isEnabled());
  assert.equal(await panel.locator('.device-update__worktree').count(), 0);
  await layout('update-git-read-only');
  await page.goBack();
  await git.and(page.locator(':focus')).waitFor();
  assert.equal(await panel.locator('.device-update__install, .device-update__policy').count(), 0);
  assert.equal(await check.innerText(), t.check);
  await check.click();
  await badge.filter({ hasText: '5' }).waitFor();
  await check.and(page.locator(':focus')).waitFor();
  assert.equal(await system.getAttribute('aria-description'), t.pending(5));
  await release.getByText(t.changes(5), { exact: true }).waitFor();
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
  await rows.filter({ hasText: 'system-trial' }).getByText(t.here).waitFor();
  await rows.filter({ hasText: feature }).waitFor();
  assert.equal(await dialog.locator('button.device-update__branch, .device-update__branch button').count(), 0);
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

  // Waiting for a check can stop at any time. The check itself changes nothing.
  const slow = Promise.withResolvers();
  trial.hold = slow.promise;
  await check.click();
  await panel.getByRole('progressbar').waitFor();
  await layout('update-checking');
  await panel.locator('.device-update__stop').click();
  await panel.getByText(t.cancelled).waitFor();
  slow.resolve();
  trial.hold = undefined;
  await check.and(page.locator(':enabled')).waitFor();
  trial.checks = 1;

  for (const outcome of ['diverged', 'offline', 'error', 'current']) {
    trial.outcome = outcome;
    // After a failure the only action starts the same read-only check over.
    await (outcome === 'current' ? panel.locator('.device-update__retry') : check).click();
    await state(outcome);
    await panel.getByText(outcome === 'error' ? t.failed : t.state[outcome]).waitFor({ state: outcome === 'current' ? 'detached' : 'visible' });
    assert.equal(await badge.getAttribute('data-visible'), 'false');
    assert.equal(await panel.locator('.device-update__install').count(), 0);
    if (outcome === 'diverged') {
      await panel.getByText(t.changes(changes.length)).waitFor();
      await page.locator('.app-notifications').click();
      await dialog.waitFor();
      assert.equal(await notice.count(), 0);
      await page.keyboard.press('Escape');
      await dialog.waitFor({ state: 'hidden' });
    }
    if (outcome === 'error') {
      await openGit();
      await running.filter({ hasText: short(runtime.snapshot.software.commit) }).waitFor();
      assert.equal(await panel.locator('[data-version="checkout"][title], [data-version="remote"][title]').count(), 0);
      await layout('update-git-error');
      await page.goBack();
      await panel.locator('.device-update__retry').waitFor();
    }
  }
  assert.equal(trial.checks, 5);
  // What the installed commit changed stays readable once nothing newer waits.
  await panel.locator('.device-update__message').getByText(history[0].message, { exact: true }).waitFor();
  assert.equal(await badge.getAttribute('data-visible'), 'false');
  trial.features.push('apply_update', 'commit_history', 'update_policy', 'save_update_policy');
  trial.outcome = 'available';
  trial.blocked = 'dirty';
  runtime.unavailable = width === 320;
  await page.reload();
  await state('available');
  if (runtime.unavailable) {
    await openGit();
    const retry = panel.locator('.device-update__system-retry');
    await retry.waitFor();
    assert.equal(await panel.locator('.device-update__mismatch').count(), 0);
    runtime.unavailable = false;
    await retry.tap();
    await running.and(page.locator(':focus')).waitFor();
    await panel.locator('.device-update__mismatch').waitFor();
    await page.goBack();
    await git.and(page.locator(':focus')).waitFor();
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
  await policy.locator('[role="switch"][aria-checked="true"]:enabled').waitFor();
  await focused(pull);
  // While it is on, one line says what the automatic update waits for.
  const waiting = policy.locator('.device-update__waiting');
  await waiting.filter({ hasText: t.waiting + ' · ' + t.dirty }).waitFor();
  assert.equal(await pull.getAttribute('aria-checked'), 'true');
  await policy.locator('[data-value="park"]:enabled').waitFor();
  trial.policy.auto_update_git_pull = false;
  await reboot.press('Enter');
  await reboot.press('ArrowDown');
  await reboot.press('Enter');
  await policy.locator('[data-value="disengaged"]:enabled').waitFor();
  await focused(reboot);
  assert.equal(await pull.getAttribute('aria-checked'), 'false');
  assert.equal(await waiting.count(), 0);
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
  trial.blocked = undefined;
}

/** The change runs after a restart. The driver starts it here, and nothing restarts by itself. */
async function checkReboot(page, trial, t, activate, layout) {
  const { origin } = new URL(page.url());
  const power = powerLabels[await page.locator('html').getAttribute('lang')];
  const api = origin + '/api/v1/system/power/';
  const ticket = 'f'.repeat(32);
  const plan = { action: 'reboot', count: 1, skipped: 0 };
  const calls = [];
  let refuse = true;
  const respond = route => {
    const request = route.request();
    const step = request.url().slice(api.length);
    calls.push(step);
    assert.deepEqual(request.postDataJSON(), step === 'preview' ? { action: 'reboot' } : { action: 'reboot', ticket });
    if (step === 'preview') return route.fulfill({ json: { ...plan, ticket } });
    if (refuse) return route.fulfill({ status: 409, json: { code: 'CONFLICT' } });
    return route.fulfill({ json: { ...plan, applied: 1, requested: true } });
  };
  await page.route(api + '**', respond);
  trial.features.push('preview_power', 'apply_power');
  await page.reload();
  const button = page.locator('.device-update__reboot');
  const dialog = page.locator('dialog.device-update__reboot-confirm[open]');
  const submit = dialog.locator('.device-confirm__submit');
  await page.locator('.maintenance-release').getByText(t.restart).waitFor();
  assert.equal(await button.innerText(), t.rebootNow);
  await layout('update-reboot');
  await activate(button);
  await submit.and(page.locator(':enabled')).waitFor();
  await layout('update-reboot-confirm');
  await activate(dialog.locator('.device-confirm__cancel'));
  await dialog.waitFor({ state: 'hidden' });
  await button.and(page.locator(':focus')).waitFor();
  assert.deepEqual(calls, ['preview'], 'closing the question restarts nothing');
  // A refused request stays with its reason, and asking again is a new request.
  await activate(button);
  await activate(submit);
  await dialog.getByText(power.conflict).waitFor();
  assert.ok(await submit.isDisabled());
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  refuse = false;
  // The Git tools change files too, so the same button waits there.
  await activate(page.locator('main a[href="/system/update/git"]'));
  await page.locator('#main-content:focus .device-update__sync').waitFor();
  // Refresh and cleanup are distinct. Cancelling maintenance must send no job.
  const before = [...trial.actions];
  for (const action of ['cleanup', 'repair']) {
    await activate(page.locator('.device-update__' + action));
    const prompt = page.locator('dialog.device-update__confirm[open]');
    await prompt.getByRole('heading', { name: t.confirm[action].title }).waitFor();
    await prompt.locator('.device-confirm__message').filter({ hasText: t.confirm[action].prompt }).waitFor();
    await activate(prompt.locator('.device-confirm__cancel'));
    await prompt.waitFor({ state: 'hidden' });
    assert.deepEqual(trial.actions, before);
  }
  await layout('update-git-reboot');
  await activate(button);
  await activate(submit);
  await dialog.waitFor({ state: 'hidden' });
  await page.locator('.cw-toast[data-open=true]').filter({ hasText: power.actions.reboot[2] }).waitFor();
  assert.deepEqual(calls, ['preview', 'preview', 'apply', 'preview', 'apply']);
  await page.unroute(api + '**', respond);
  await page.goBack();
  // The page gives the focus back to the row that was used. A key pressed before that goes to the wrong place.
  await page.locator('main a[href="/system/update/git"]:focus').waitFor();
  await button.waitFor();
}

async function checkActions(page, trial, t, activate, layout) {
  const panel = page.locator('.device-update');
  const confirm = page.locator('dialog.device-update__confirm');
  const cancel = confirm.locator('.device-confirm__cancel');
  const submit = confirm.locator('.device-confirm__submit');
  const review = async (action, target) => {
    await cancel.and(page.locator(':focus')).waitFor();
    await confirm.getByRole('heading', { name: t.confirm[action].title }).waitFor();
    await confirm.locator('.device-confirm__message').filter({ hasText: t.confirm[action].prompt }).filter({ hasText: short(target) }).waitFor();
  };
  const outcome = async (value, ...warnings) => {
    // An open tool shows the result above the card behind it.
    const status = page.locator('.device-update[data-outcome="' + value + '"] [data-status]').last();
    await status.getByText(value === 'applying' ? t.applying.install : t.result[value]).waitFor();
    for (const text of [t.installRecordFailed, t.jobReceiptFailed]) {
      assert.equal(await status.getByText(text, { exact: true }).count(), Number(warnings.includes(text)), text);
    }
  };
  const installed = hash => panel.locator('.device-update__history .system-row__side, [data-version="checkout"][title="' + hash + '"]')
    .filter({ hasText: short(hash) }).first().waitFor();
  const apply = async (opener, action, name, target, options = {}) => {
    await activate(opener);
    await review(options.local ? 'local' : action, target);
    if (options.local) {
      assert.equal(await submit.innerText(), t.confirm.local.action);
      await layout('update-local-confirm');
    }
    trial.expected = { action, name, target, outcome: 'applied', ...options };
    await activate(submit);
    await confirm.waitFor({ state: 'hidden' });
    await installed(target);
    const unknown = options.loseReply || options.wrongBranch;
    await outcome(unknown ? 'unknown' : 'applied');
    if (!unknown) return;
    // The tool stays open with a result that needs reading.
    await page.keyboard.press('Escape');
    await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  };
  const check = panel.locator('.device-update__check');
  const install = panel.locator('.device-update__install');
  // Divergence requires an explicit recovery choice even on writable devices.
  trial.outcome = 'diverged';
  await activate(check);
  await page.locator('.device-update[data-state="diverged"]').waitFor();
  assert.equal(await install.count(), 0);
  assert.deepEqual(trial.actions, []);
  trial.outcome = 'available';
  await activate(check);
  await page.locator('.device-update[data-state="available"]').waitFor();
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
  // A failed installation offers two ways on. Retry checks again and asks again.
  const retryInstall = panel.locator('.device-update__retry');
  await activate(panel.locator('.device-update__dismiss'));
  await panel.getByText(t.result.dirty).waitFor({ state: 'detached' });
  // The failed attempt left only a stored comparison, which cannot be installed.
  assert.equal(await install.count(), 0);
  await activate(check);
  await activate(install);
  assert.ok(!(await confirm.innerText()).includes(t.keep));
  // Not enough storage leaves the same two ways on.
  trial.expected.outcome = 'no_space';
  await activate(submit);
  await outcome('no_space', t.jobReceiptFailed);
  trial.expected.outcome = 'dirty';
  await activate(retryInstall);
  await activate(submit);
  await outcome('dirty', t.jobReceiptFailed);
  const failedChecks = trial.checks;
  await activate(retryInstall);
  await review('install', changes[0].hash);
  assert.equal(trial.checks, failedChecks + 1);
  assert.deepEqual(trial.actions, ['install', 'install', 'install']);
  // The same window now asks to save what was changed here.
  await confirm.locator('.device-confirm__message').filter({ hasText: t.keep }).waitFor();
  await layout('update-keep');

  // Hold the request until the browser actually shows pending state.
  const gate = Promise.withResolvers();
  const bothFailed = page.viewportSize().width === 320;
  trial.expected = { ...trial.expected, outcome: 'applied', hold: gate.promise, keep: true, kept: 'refs/carrot/kept/1',
    install_record: 'failed', job_receipt: bothFailed ? 'failed' : 'saved' };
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
  assert.equal(await panel.getByText(t.kept, { exact: true }).count(), 1);
  await installed(changes[0].hash);
  // What was installed stays readable after the new report has nothing pending.
  await panel.locator('.maintenance-release').getByText(t.changes(changes.length), { exact: true }).waitFor();
  await panel.getByText(changes[0].message).waitFor();
  await layout('update-applied');
  await checkReboot(page, trial, t, activate, layout);

  const branches = panel.locator('.device-update__branches');
  const rows = page.getByRole('dialog').locator('.device-update__branch');
  await activate(branches);
  await rows.filter({ hasText: feature }).waitFor();
  await layout('update-switch');
  await apply(rows.filter({ hasText: feature }), 'switch', other, history[1].hash);
  // Both branches now exist on the device. Going back and forth never needs another check.
  const checks = trial.checks;
  for (const [name, item, target] of [[upstream, 'system-trial', changes[0].hash], [other, feature, history[1].hash]]) {
    await activate(branches);
    await apply(rows.filter({ hasText: item }), 'switch', name, target);
  }
  // A branch that no remote lists can only be reached as a device branch.
  trial.addLocal('bench', history[2].hash);
  await page.reload();
  await activate(branches);
  await apply(page.getByRole('dialog').locator('[data-group=""] .device-update__resume'), 'resume', 'bench', history[2].hash, { local: true });
  await activate(branches);
  await apply(rows.filter({ hasText: feature }), 'switch', other, history[1].hash);
  assert.equal(trial.checks, checks);
  trial.legacyPages = page.viewportSize().width === 844;
  const beforeSwitch = trial.searches.length;
  await activate(panel.locator('.device-update__history'));
  const dialog = page.getByRole('dialog');
  const entries = dialog.locator('.maintenance-commit');
  const query = dialog.locator('.maintenance-history__fields input[type=search]');
  const date = dialog.locator('.maintenance-history__fields').getByRole('combobox');
  const pick = async value => {
    await activate(date);
    await activate(dialog.getByRole('option', { name: value || t.allDates, exact: true }));
  };
  // Older commits load by themselves near the end of the list.
  const older = () => dialog.locator('.cw-dialog__body').evaluate(element => { element.scrollTop = element.scrollHeight; });
  await entries.nth(49).waitFor({ state: 'attached' });
  const first = trial.searches.at(-1);
  assert.equal(first.offset, 0);
  assert.equal(await entries.count(), 50);
  trial.conflict = true;
  await older();
  const retry = dialog.locator('.maintenance-history__retry');
  await retry.waitFor();
  assert.equal(await entries.count(), 0);
  assert.equal(trial.reads, first.reads);
  await activate(retry);
  await entries.nth(49).waitFor({ state: 'attached' });
  assert.deepEqual(trial.searches.at(-1), { ...first, reads: first.reads + 1 });
  assert.equal(await entries.count(), 50);
  await older();
  await entries.nth(50).waitFor({ state: 'attached' });
  assert.equal(await entries.count(), 100);
  assert.deepEqual(trial.searches.slice(beforeSwitch).map(search => search.offset), [0, 50, 0, 50]);
  if (!trial.legacyPages) {
    assert.notEqual(trial.searches.at(-3).cursor, trial.searches.at(-1).cursor);
    await query.fill('Maintenance');
    await pick('2026-11-20');
    await dialog.getByRole('status').filter({ hasText: '50+ / 100+' }).waitFor();
    await entries.getByText('Maintenance 49', { exact: true }).waitFor({ state: 'attached' });
    await older();
    await entries.getByText('Maintenance 99', { exact: true }).waitFor({ state: 'attached' });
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
    await activate(page.locator('main a[href="/system/update/git"]'));
    await page.locator('#main-content:focus .cw-page-back[href="/system/update"]').waitFor();
    await page.goBack();
    await page.waitForURL('**/system/update');
    // Keyboard navigation must finish restoring focus before Enter opens history.
    if (page.viewportSize().width !== 320) await page.locator('#main-content:focus .device-update__history').waitFor();
    await activate(panel.locator('.device-update__history'));
    await entries.nth(99).waitFor({ state: 'attached' });
    assert.equal(await query.inputValue(), 'Maintenance');
    await date.filter({ hasText: '2026-11-20' }).waitFor();
    await page.waitForFunction(top => Math.abs(document.querySelector('dialog[open] .cw-dialog__body').scrollTop - top) <= 1, top);
    assert.equal(trial.searches.length, requests);
    await older();
    await entries.getByText('Maintenance 149', { exact: true }).waitFor({ state: 'attached' });
    assert.equal(trial.searches.at(-1).offset, 102);
    await pick('');
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    await activate(panel.locator('.device-update__history'));
  }
  await query.fill('dashboard');
  await entries.getByText(archive.at(-1).message).waitFor();
  assert.equal(await entries.count(), 2);
  await pick('2025-09-04');
  await entries.getByText(archive.at(-1).message).waitFor({ state: 'hidden' });
  await entries.getByText(old.message).waitFor();
  assert.deepEqual(trial.searches.at(-1), { head: history[1].hash, query: 'dashboard', date: '2025-09-04', offset: 0, reads: trial.reads });
  await layout('update-archive');
  await apply(entries.locator('.device-update__restore'), 'restore', null, old.hash);
  await page.locator('.device-update[data-state="detached"]').waitFor();
  // Returning to a branch becomes the main action next to the check.
  await panel.getByText(t.state.detached).waitFor();
  await check.waitFor();
  // Three buttons fit beside or below each other. The toast would cover them.
  await page.locator('.cw-toast[data-open=true]').waitFor({ state: 'detached' });
  await panel.locator('.device-update__reboot').waitFor();
  await layout('update-reboot-detached');
  await activate(panel.locator('.device-update__back'));
  await rows.first().waitFor();
  await layout('update-detached');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await activate(panel.locator('.device-update__history'));
  await entries.getByText(old.message).waitFor();
  assert.equal(await query.inputValue(), '');
  await date.filter({ hasText: t.allDates }).waitFor();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await activate(branches);
  await rows.first().waitFor();
  assert.equal(await rows.count(), 3);
  await layout('update-resume');
  // Even matching write and status replies cannot confirm a different branch at the requested hash.
  await apply(rows.filter({ hasText: feature }), 'resume', feature, history[1].hash,
    { loseReply: page.viewportSize().width === 320, wrongBranch: page.viewportSize().width === 844 });
  await page.locator('.device-update[data-state="current"]').waitFor();
  assert.deepEqual(trial.actions, ['install', 'install', 'install', 'install', 'switch', 'switch', 'switch', 'resume', 'switch', 'restore', 'resume']);
}
