import assert from 'node:assert/strict';
import { remoteLabels } from '../apps/web/src/device/update/remote-labels.ts';

const origin = 'https://example.org/carrot/openpilot.git';
const replacement = 'https://example.org/carrot/long-repository-name-for-narrow-screen-review.git';
const upstream = 'git@example.org:fork/openpilot.git';
const remoteBranch = { name: 'upstream/staging', hash: '187e04fa'.repeat(5) };

export function remoteTrial() {
  const entries = new Map([['origin', origin], ['private', null]]);
  const snapshot = () => ({ revision: String(generation), remotes: Array.from(entries, ([name, url]) => ({ name, url })) });
  let generation = 1;
  return {
    reads: 0, writes: [], failRead: false, conflict: false, loseReply: false,
    queries: [], offline: false,
    async branches(route) {
      const request = route.request();
      assert.equal(request.method(), 'POST');
      this.queries.push(request.postDataJSON());
      assert.deepEqual(this.queries.at(-1), { name: 'upstream', expected: snapshot().revision });
      if (this.offline) return route.fulfill({ status: 503 });
      return route.fulfill({ json: [remoteBranch] });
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
  const t = remoteLabels[await page.locator('html').getAttribute('lang')];
  const narrow = page.viewportSize().width === 320;
  const section = page.locator('.device-update__remotes');
  const dialog = page.getByRole('dialog');
  const data = trial.remotes;
  const action = name => section.getByRole('button', { name, exact: true });
  const edit = name => action(t.edit + ' · ' + name);
  const name = section.getByRole('textbox', { name: t.name, exact: true });
  const url = section.getByRole('textbox', { name: t.url, exact: true });
  const review = action(t.review);
  const save = dialog.getByRole('button', { name: t.save, exact: true });
  const status = key => section.locator('[data-notice="' + key + '"]').filter({ hasText: t[key] }).waitFor();
  const check = page.locator('.device-update__check');
  assert.equal(await section.count(), 0, 'older host does not expose remote management');
  assert.equal(data.reads, 0);
  trial.features.push('update_remotes');
  if (narrow) {
    data.failRead = true;
    await page.reload();
    await status('loadError');
    data.failRead = false;
    await activate(section.getByRole('button'));
    await section.getByText(t.readOnly).waitFor();
    assert.equal(await section.getByRole('button').count(), 0);
  }
  trial.features.push('save_update_remote', 'remote_branches');
  trial.outcome = 'available';
  await page.reload();
  await section.getByText(t.hidden).waitFor();
  await activate(check);
  await page.locator('.device-update__pending').filter({ hasText: '5' }).waitFor();
  const before = { checks: trial.checks, reads: trial.reads };
  await activate(edit('origin'));
  await url.and(page.locator(':focus')).waitFor();
  assert.equal(await url.inputValue(), origin);
  assert.ok(await review.isDisabled());
  await url.fill('https://user@example.org/openpilot.git');
  await section.getByText(t.invalidUrl).waitFor();
  assert.ok(await review.isDisabled());
  await url.fill(replacement);
  await activate(review);
  await dialog.getByText(origin, { exact: true }).waitFor();
  await dialog.getByText(replacement, { exact: true }).waitFor();
  await layout('update-remote-confirm');
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  assert.equal(data.writes.length, 0);
  assert.equal(await url.inputValue(), replacement);
  await activate(review);
  await activate(save);
  await status('saved');
  await section.getByText(replacement, { exact: true }).waitFor();
  assert.deepEqual(data.writes, [{ name: 'origin', url: replacement, expected: '1' }]);
  assert.equal(trial.reads, before.reads + 1);
  assert.equal(trial.checks, before.checks, 'config change never fetches');
  assert.equal(await page.locator('.device-update__pending, [data-version="remote"][title]').count(), 0);
  await layout('update-remotes');

  await activate(action(t.add));
  await name.fill('origin');
  await url.fill(upstream);
  await section.getByText(t.duplicate).waitFor();
  assert.ok(await review.isDisabled());
  await name.fill('upstream');
  await layout('update-remote-add');
  await activate(review);
  await activate(save);
  await status('saved');
  await section.getByText(upstream, { exact: true }).waitFor();
  assert.deepEqual(data.writes[1], { name: 'upstream', url: upstream, expected: '2' });
  if (narrow) {
    const reads = data.reads;
    for (const [failure, message] of [['conflict', 'conflict'], ['loseReply', 'unknown']]) {
      data[failure] = true;
      await activate(edit('upstream'));
      await url.fill(origin);
      await activate(review);
      await activate(save);
      await status(message);
    }
    await section.getByText(origin, { exact: true }).waitFor();
    assert.equal(data.reads, reads + 2);
    assert.deepEqual(data.writes.slice(2), ['3', '4'].map(expected => ({ name: 'upstream', url: origin, expected })));
  }
  assert.equal(trial.checks, before.checks);
  assert.deepEqual(data.queries, []);
  if (narrow) {
    data.offline = true;
    await activate(action(t.browse + ' · upstream'));
    await status('browseError');
    assert.equal(await dialog.count(), 0);
    data.offline = false;
  }
  await activate(action(t.browse + ' · upstream'));
  await dialog.getByText(remoteBranch.name, { exact: true }).waitFor();
  assert.equal(await dialog.locator('.device-update__branch').count(), 1);
  const previous = trial.actions.length;
  await activate(dialog.locator('.device-update__switch'));
  const confirm = page.locator('dialog.device-update__confirm');
  await confirm.locator('[title="' + remoteBranch.hash + '"]').waitFor();
  assert.equal(trial.actions.length, previous);
  trial.expected = { action: 'switch', name: remoteBranch.name, target: remoteBranch.hash, outcome: 'applied' };
  await activate(confirm.locator('.device-update__submit'));
  await page.locator('.device-update[data-outcome="applied"] [data-version="checkout"][title="' + remoteBranch.hash + '"]').waitFor();
  assert.equal(trial.actions.length, previous + 1);
  assert.equal(data.queries.length, narrow ? 2 : 1);
  assert.equal(trial.checks, before.checks);
}
