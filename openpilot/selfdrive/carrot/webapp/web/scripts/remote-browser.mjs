import assert from 'node:assert/strict';
import { labels } from '../apps/web/src/device/update/labels.ts';
import { remoteLabels } from '../apps/web/src/device/update/remote-labels.ts';

const origin = 'https://example.org/carrot/openpilot.git';
const replacement = 'https://example.org/carrot/long-repository-name-for-narrow-screen-review.git';
const upstream = 'git@example.org:fork/openpilot.git';
const official = { name: 'carrot-official/carrot-wip', hash: '2a451ccb'.repeat(5) };
const remoteBranch = { name: 'upstream/staging', hash: '187e04fa'.repeat(5) };
// The device already has a branch of this name that follows origin.
const taken = { name: 'upstream/system-trial', hash: '2b7cd015'.repeat(5) };

export function remoteTrial() {
  const entries = new Map([['origin', origin], ['private', null]]);
  const snapshot = () => ({ revision: String(generation), remotes: Array.from(entries, ([name, url]) => ({ name, url })) });
  let generation = 1;
  return {
    reads: 0, writes: [], failRead: false, conflict: false, loseReply: false,
    queries: [], offline: false,
    async branches(route, origin) {
      const request = route.request();
      assert.equal(request.method(), 'POST');
      const { name, expected } = request.postDataJSON();
      assert.equal(expected, snapshot().revision);
      this.queries.push(name);
      const branches = { origin, 'carrot-official': [official], upstream: this.offline ? undefined : [remoteBranch, taken] }[name];
      return branches ? route.fulfill({ json: branches }) : route.fulfill({ status: 503 });
    },
    async respond(route, features, reconcile, invalidate) {
      const request = route.request();
      if (request.method() === 'GET') {
        this.reads++;
        return this.failRead ? route.fulfill({ status: 503 }) : route.fulfill({ json: snapshot() });
      }
      assert.equal(request.method(), 'POST');
      assert.ok(features.includes('save_update_remote'));
      const body = request.postDataJSON();
      this.writes.push(body);
      assert.equal(body.expected, snapshot().revision);
      generation++;
      if (this.conflict) {
        this.conflict = false;
        entries.set('upstream', 'https://example.org/other/openpilot.git');
        reconcile();
        return route.fulfill({ status: 409 });
      }
      entries.set(body.name, body.url);
      invalidate();
      if (this.loseReply) {
        this.loseReply = false;
        reconcile();
        return route.abort('connectionreset');
      }
      return route.fulfill({ json: snapshot() });
    },
  };
}

export async function checkRemotes(page, trial, activate, layout) {
  const locale = await page.locator('html').getAttribute('lang');
  const t = remoteLabels[locale];
  const git = labels[locale];
  const narrow = page.viewportSize().width === 320;
  const section = page.locator('.device-update__remotes');
  const confirm = page.locator('dialog.device-update__confirm');
  const tool = key => page.locator('.device-update__' + key);
  const panel = key => page.locator('dialog.maintenance-git--' + key);
  const close = async key => {
    await page.keyboard.press('Escape');
    await panel(key).waitFor({ state: 'hidden' });
    await tool(key).and(page.locator(':focus')).waitFor();
  };
  const data = trial.remotes;
  const combo = section.getByRole('combobox', { name: t.title, exact: true });
  const name = section.getByRole('textbox', { name: t.name, exact: true });
  const url = section.getByRole('textbox', { name: t.url, exact: true });
  const add = section.getByRole('checkbox', { name: t.add, exact: true });
  const submit = section.locator('.device-update__remote-submit');
  const save = confirm.locator('.device-confirm__submit');
  const message = text => confirm.locator('.device-confirm__message').filter({ hasText: text }).waitFor();
  const status = key => section.locator('[data-notice="' + key + '"]').filter({ hasText: t[key] }).waitFor();
  const check = page.locator('.device-update__check');
  const link = page.locator('main a[href="/system/update/git"]');
  const openGit = async () => {
    await activate(link);
    await page.locator('#main-content:focus .cw-page-back[href="/system/update"]').waitFor();
  };
  const goHome = async () => {
    await page.locator('.cw-page-back[href="/system/update"]').click();
    await link.waitFor();
  };
  const typeAddress = async () => {
    await activate(combo);
    await activate(section.getByRole('option', { name: t.other, exact: true }));
    await url.waitFor();
  };
  await openGit();
  assert.ok(await tool('repository').isDisabled(), 'older host does not expose remote management');
  assert.equal(data.reads, 0);
  trial.features.push('update_remotes');
  if (narrow) {
    data.failRead = true;
    await page.reload();
    await activate(tool('repository'));
    await status('loadError');
    data.failRead = false;
    await activate(section.locator('.device-update__remote-retry'));
    await section.getByText(t.readOnly).waitFor();
    assert.ok(await submit.isDisabled());
    await close('repository');
  }
  trial.features.push('save_update_remote', 'remote_branches', 'update_worktree');
  trial.outcome = 'available';
  trial.worktree = { staged: 1, unstaged: 2 };
  await page.reload();
  await page.locator('.device-update__worktree').getByText(git.worktree(1, 2)).waitFor();
  await goHome();
  await activate(check);
  await page.locator('.maintenance-release').getByText(git.changes(5), { exact: true }).waitFor();
  await link.getByText('carrot/openpilot', { exact: true }).waitFor();
  await openGit();
  await layout('update-git');
  await activate(tool('repository'));
  await section.locator('[data-remote="private"]').getByText(t.hidden).waitFor();
  const before = { checks: trial.checks, reads: trial.reads };
  assert.ok(await submit.isDisabled(), 'the repository in use needs no change');
  await typeAddress();
  assert.equal(await name.inputValue(), 'origin');
  await url.fill('https://user@example.org/openpilot.git');
  await section.getByText(t.invalidUrl).waitFor();
  assert.ok(await submit.isDisabled());
  await url.fill(replacement);
  await activate(submit);
  await message(replacement);
  await layout('update-remote-confirm');
  await page.keyboard.press('Escape');
  await confirm.waitFor({ state: 'hidden' });
  await panel('repository').waitFor();
  assert.equal(data.writes.length, 0);
  assert.equal(await url.inputValue(), replacement);
  await activate(submit);
  await activate(save);
  await panel('repository').waitFor({ state: 'hidden' });
  await page.locator('.cw-toast').getByText(t.saved).waitFor();
  await tool('repository').and(page.locator(':focus')).waitFor();
  assert.deepEqual(data.writes, [{ name: 'origin', url: replacement, expected: '1' }]);
  assert.equal(trial.reads, before.reads + 1);
  assert.equal(trial.checks, before.checks, 'config change never fetches');

  await activate(tool('repository'));
  await add.press('Space');
  await typeAddress();
  assert.equal(await name.inputValue(), 'upstream');
  await name.fill('my fork');
  await section.getByRole('alert').filter({ hasText: t.invalidName }).waitFor();
  assert.equal(await name.getAttribute('aria-invalid'), 'true');
  await url.fill(upstream);
  assert.ok(await submit.isDisabled());
  await name.fill('upstream');
  await layout('update-remote-add');
  await activate(submit);
  await activate(save);
  await panel('repository').waitFor({ state: 'hidden' });
  assert.deepEqual(data.writes[1], { name: 'upstream', url: upstream, expected: '2' });
  if (narrow) {
    await activate(tool('repository'));
    await add.press('Space');
    await typeAddress();
    for (const [failure, key] of [['conflict', 'conflict'], ['loseReply', 'unknown']]) {
      data[failure] = true;
      await url.fill(origin);
      await activate(submit);
      await activate(save);
      await status(key);
      assert.equal(await url.inputValue(), origin);
    }
    await section.locator('[data-remote="upstream"]').getByText('carrot/openpilot').waitFor();
    assert.deepEqual(data.writes.slice(2), ['3', '4'].map(expected => ({ name: 'upstream', url: origin, expected })));
    await close('repository');
  }
  assert.equal(trial.checks, before.checks);
  assert.deepEqual(data.queries, []);

  // Refreshing the branch asks first and then only reads the remote.
  trial.outcome = 'available';
  await activate(tool('sync'));
  await confirm.getByRole('heading', { name: git.confirm.sync.title }).waitFor();
  await activate(confirm.locator('.device-confirm__cancel'));
  assert.equal(trial.checks, before.checks);
  await activate(tool('sync'));
  await activate(save);
  await page.locator('.cw-toast').getByText(git.synced).waitFor();
  assert.equal(trial.checks, ++before.checks);

  // An earlier commit is chosen first, then confirmed.
  await activate(tool('undo'));
  const undo = panel('undo').locator('.device-update__undo-submit');
  await undo.and(page.locator(':enabled')).waitFor();
  await activate(undo);
  await confirm.getByRole('heading', { name: git.undo }).waitFor();
  await layout('update-undo');
  await page.keyboard.press('Escape');
  await confirm.waitFor({ state: 'hidden' });
  await close('undo');
  await goHome();

  // Every remote is read once per visit. One that fails does not hide the others.
  const row = name => panel('branches').locator('.device-update__branch').filter({ hasText: name });
  data.offline = narrow;
  await activate(tool('branches'));
  await row('system-trial').first().waitFor();
  if (narrow) {
    await panel('branches').locator('[data-group="upstream"]').getByText(git.branchError).waitFor();
    data.offline = false;
    await activate(panel('branches').locator('.device-update__rescan'));
  }
  await row('staging').waitFor();
  await panel('branches').locator('[data-group="private"]').getByText(git.branchError).waitFor();
  assert.deepEqual(data.queries, Array(narrow ? 2 : 1).fill(['origin', 'private', 'upstream']).flat());
  const occupied = panel('branches').locator('[data-group="upstream"] .device-update__branch').filter({ hasText: 'system-trial' });
  await occupied.getByText(git.occupied('origin/system-trial')).waitFor();
  assert.equal(await occupied.evaluate(element => element.localName), 'div');
  await layout('update-remote-branches');
  const previous = trial.actions.length;
  await activate(row('staging'));
  await message(remoteBranch.hash.slice(0, 9));
  assert.equal(trial.actions.length, previous);
  // Edited files are saved before they are replaced, and the window says so.
  await message(git.keep);
  trial.expected = { action: 'switch', name: remoteBranch.name, target: remoteBranch.hash, outcome: 'applied', keep: true };
  trial.worktree = null;
  await activate(save);
  await page.locator('.device-update[data-outcome="applied"] .device-update__history').filter({ hasText: remoteBranch.hash.slice(0, 9) }).waitFor();
  assert.equal(trial.actions.length, previous + 1);
  await openGit();
  await page.locator('.device-update__worktree').getByText(git.worktreeError).waitFor();

  // Recovery must use the verified official listing even when following a different remote.
  await activate(tool('reset'));
  const own = panel('branches').locator('.device-update__branch');
  await own.filter({ hasText: 'carrot-wip' }).and(page.locator(':enabled')).waitFor();
  assert.equal(await panel('branches').locator('section[data-group]').count(), 1);
  await activate(own.filter({ hasText: 'carrot-wip' }));
  await confirm.getByRole('heading', { name: git.confirm.reset.title }).waitFor();
  assert.equal(data.queries.at(-1), 'carrot-official');
  await message(official.hash.slice(0, 9));
  await message(git.keep);
  trial.expected = { action: 'recover', name: official.name, target: official.hash, keep: true, outcome: 'dirty' };
  await layout('update-reset');
  await activate(save);
  // A refusal keeps the tool open with its reason.
  await panel('branches').locator('.device-update__job[data-status="failed"]').getByText(git.result.dirty).waitFor();
  assert.equal(trial.actions.length, previous + 2);
  await layout('update-reset-refused');
  await page.keyboard.press('Escape');
  await panel('branches').waitFor({ state: 'hidden' });
  assert.equal(trial.checks, before.checks);
}
