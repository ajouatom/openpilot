import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import initial from '../../schemas/fixtures/jobs.json' with { type: 'json' };
import { labels } from '../apps/web/src/device/notifications/labels.ts';
import { labels as updateLabels } from '../apps/web/src/device/update/labels.ts';

const path = '/api/v1/jobs';
const cancel = 'POST ' + path + '/8/cancel';
const longId = 'job-' + 'a'.repeat(96);
const clear = 'DELETE ' + path + '/finished';

const head = 'a1b2c3d4'.repeat(5);
const commits = ['Improve search', 'Fix display scale'].map((message, i) =>
  ({ hash: ('ae8b61c' + i).repeat(5), message, committed_at: '2026-12-19T12:00:00+09:00' }));
const report = (state, changes = []) => ({
  state, head, target: changes[0]?.hash ?? head, version: '0.10.2', target_version: '0.10.2',
  branch: 'release', upstream: 'origin/release', checked_at: 1700000000, pending_count: changes.length,
  shallow: false, branches: [], history: [], changes,
});

function notificationTrial() {
  const { jobs } = structuredClone(initial);
  const epoch = Date.now() - 1_000;
  for (const job of jobs) {
    job.created_at_ms += epoch;
    job.updated_at_ms += epoch;
    if (job.status === 'partial_failure') job.job_id = longId;
  }
  const running = jobs.find(job => job.job_id === '8');
  return {
    jobs, writes: [], update: report('current'), started: head, readOnly: false, unavailable: false,
    async respond(route) {
      const request = route.request();
      const { pathname, search } = new URL(request.url());
      if (request.method() === 'GET') {
        if (pathname === '/api/v1/capabilities') {
          // Exercise the HTTP fallback without changing other pages' real stream capabilities.
          const data = await (await route.fetch()).json();
          data.supported_features = ['capabilities', 'system_status', 'update_status', 'list_jobs', 'get_job', 'read_log_upload'];
          if (!this.readOnly) data.supported_features.push('cancel_job', 'clear_finished_jobs');
          return route.fulfill({ json: data });
        }
        if (pathname === '/api/v1/system/update') return route.fulfill({ json: this.update });
        if (pathname === '/api/v1/logs/upload/' + longId) return route.fulfill({ json: {
          job: jobs.find(job => job.job_id === longId), target: 'https://upload.invalid', bytes: 1024, total_bytes: 2048,
          completed: true, notified: true, share_text: '# Carrot Dashcam Upload', failed: [], retryable: false, include_all: false, segments: [],
        } });
        if (pathname === '/api/v1/system/status') return route.fulfill({ json: {
          identity: {}, software: { commit: this.started, branch: 'release' }, connectivity: {}, failed_fields: [],
          runtime: { state: 'unavailable', uptime_seconds: null },
        } });
        if (pathname !== path) return route.fallback();
        assert.equal(search, '');
        if (this.wait) await this.wait;
        if (this.unavailable) return route.fulfill({ status: 503 });
        return route.fulfill({ json: { jobs: this.jobs } });
      }
      const action = request.method() + ' ' + pathname + search;
      this.writes.push(action);
      assert.ok(!this.readOnly);
      assert.equal(request.postData(), null);
      if (action === cancel) {
        assert.ok(running.cancelable);
        Object.assign(running, { status: 'cancel_requested', cancelable: false, updated_at_ms: epoch + 110 });
        this.jobs = [running, ...this.jobs.filter(job => job !== running)];
        return route.fulfill({ status: 202, json: running });
      }
      assert.equal(action, clear);
      this.jobs = this.jobs.filter(job => ['queued', 'running', 'cancel_requested', 'cancel_refused'].includes(job.status));
      return route.fulfill({ status: 204 });
    },
  };
}

export async function checkNotifications(page, base, checkAccessibility) {
  const trial = notificationTrial();
  const api = base + '/api/v1/**';
  const respond = route => trial.respond(route);
  const width = page.viewportSize().width;
  const bell = page.locator('.app-notifications');
  const count = page.locator('.app-notifications__count');
  const dialog = page.locator('dialog.notification-center[open]');
  const rows = dialog.locator('li[data-job-id]');
  const row = id => dialog.locator('li[data-job-id="' + id + '"]');
  const expand = id => row(id).locator('.notification-center__toggle').click();
  const close = async () => {
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
    await bell.and(page.locator(':focus')).waitFor();
  };
  const loading = Promise.withResolvers();
  if (width === 320) trial.wait = loading.promise;
  await page.route(api, respond);
  try {
    await page.goto(base + '/system');
    await bell.waitFor();
    const t = labels[await page.locator('html').getAttribute('lang')];
    if (width === 320) {
      await bell.tap();
      await dialog.getByText(t.loading).waitFor();
      trial.unavailable = true;
      loading.resolve();
    } else {
      await count.filter({ hasText: '9' }).waitFor();
      await bell.press('Enter');
    }
    await dialog.getByText(t.title, { exact: true }).waitFor();
    if (trial.unavailable) {
      await dialog.getByText(t.loadError).waitFor();
      trial.unavailable = false;
      await dialog.locator('.notification-center__retry').click();
      await dialog.getByText(t.loadError).waitFor({ state: 'hidden' });
    }
    await count.filter({ hasText: '9' }).waitFor();
    await row(5).waitFor();
    assert.equal(await rows.count(), initial.jobs.length);
    await expand(5);
    await count.filter({ hasText: '8' }).waitFor();
    assert.equal(await row(5).getAttribute('data-read'), 'true');
    const result = row(5).locator('.notification-result__open');
    await result.waitFor();
    const git = initial.jobs.find(job => job.job_id === '5').git;
    const outcome = updateLabels[await page.locator('html').getAttribute('lang')].result[git.outcome];
    await row(5).getByText(outcome, { exact: true }).waitFor();
    await row(5).getByText(t.git[git.action], { exact: true }).waitFor();
    for (const commit of [git.head, git.target]) await row(5).getByText(commit, { exact: true }).waitFor();
    await checkAccessibility();
    assert.equal(await dialog.evaluate(el => document.documentElement.scrollWidth > innerWidth ||
      [el, ...el.querySelectorAll('.cw-dialog__body')].some(item => item.scrollWidth > item.clientWidth)), false);
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'notifications-' + width + '.png'),
    });

    await result.click();
    await page.waitForURL(base + '/system/update');
    await page.locator('.device-update').waitFor();
    await dialog.waitFor({ state: 'hidden' });
    // Back returns to the screen under the list. The list itself opens again from the bell.
    const reopen = async () => {
      await page.waitForURL(base + '/system');
      assert.equal(await dialog.count(), 0);
      await bell.click();
      await rows.first().waitFor();
    };
    await page.goBack();
    await reopen();
    const assistant = initial.jobs.find(job => job.kind === 'assistant_tools').job_id;
    await expand(assistant);
    await row(assistant).getByText(t.kind.assistant_tools, { exact: true }).waitFor();
    await row(assistant).getByText(t.failedHint, { exact: true }).waitFor();
    await row(assistant).locator('.notification-result__open').click();
    await page.waitForURL(base + '/system/diagnostics/assistant');
    await page.goBack();
    await reopen();
    await expand(longId);
    await row(longId).getByText(t.status.partial_failure).waitFor();
    await row(longId).getByText(t.results(2, 1, 3)).waitFor();
    assert.equal(await row(longId).evaluate(el => el.scrollWidth > el.clientWidth), false);
    // A transfer opens its own result. The logs page alone would show nothing new.
    assert.equal(await row(longId).locator('.notification-result__open').count(), 0);
    await row(longId).locator('.notification-result__upload').click();
    const transfer = page.locator('dialog.log-upload-details');
    await transfer.locator('.log-job__share textarea').waitFor();
    await page.keyboard.press('Escape');
    await transfer.waitFor({ state: 'detached' });
    await dialog.locator('.notification-center__read-all').click();
    await page.locator('.app-notifications__count[data-visible="false"]').waitFor({ state: 'attached' });
    assert.equal(await dialog.locator('li[data-read="true"]').count(), initial.jobs.length);
    await expand(8);
    assert.deepEqual(trial.writes, []);
    await row(8).locator('.notification-result__cancel').click();
    await dialog.locator('li[data-job-id="8"][data-status="cancel_requested"]').waitFor();
    assert.ok((await row(8).innerText()).includes(t.status.cancel_requested));
    await dialog.locator('.notification-center__clear').click();
    const confirm = page.locator('.notification-center__confirm-clear');
    await confirm.waitFor();
    await dialog.locator('.notification-center__cancel:focus').press('Enter');
    await dialog.locator('.notification-center__clear:focus').press('Enter');
    assert.deepEqual(trial.writes, [cancel]);
    await confirm.click();
    await confirm.waitFor({ state: 'hidden' });
    await row(8).waitFor();
    await row(5).waitFor({ state: 'detached' });
    assert.deepEqual(await rows.evaluateAll(items => items.map(el => el.dataset.jobId).sort()), ['6', '7', '8', '9']);
    await close();

    // A terminal receipt from another tab refreshes local Git status without checking the remote.
    Object.assign(trial.jobs.find(job => job.job_id === '9'), { status: 'succeeded', succeeded: 1, updated_at_ms: Date.now() });
    const status = page.waitForResponse(base + '/api/v1/system/update');
    await bell.click();
    await dialog.locator('[data-job-id="9"][data-status="succeeded"]').waitFor();
    assert.equal((await status).request().method(), 'GET');
    await close();

    // Commits ready to install are news of their own: a tip by the bell, then one row at the top of the list.
    trial.update = report('available', commits);
    const tip = page.locator('.app-tip');
    await page.reload();
    await tip.waitFor({ state: 'attached' });
    assert.equal(await tip.innerText(), t.tip.update);
    // The narrowest phones have no room for the words. The bell counts the update there.
    if (await tip.isVisible()) await tip.click();
    else await bell.click();
    await row('update').waitFor();
    assert.equal(await rows.first().getAttribute('data-job-id'), 'update');
    assert.equal(await row('update').getAttribute('data-read'), 'false');
    await expand('update');
    const news = row('update').locator('.notification-result__changes');
    await news.getByText(t.changes(2), { exact: true }).waitFor();
    for (const text of [head.slice(0, 9), commits[0].message, commits[1].message]) assert.ok((await news.innerText()).includes(text));
    await checkAccessibility();
    assert.equal(await dialog.evaluate(el => [el, ...el.querySelectorAll('.cw-dialog__body')].some(item => item.scrollWidth > item.clientWidth)), false);
    await close();
    assert.equal(await tip.count(), 0);
    await bell.click();
    await expand('update');
    await row('update').locator('.notification-result__open').click();
    await page.waitForURL(base + '/system/update');
    await dialog.waitFor({ state: 'hidden' });
    await page.goBack();
    await page.waitForURL(base + '/system');
    // Clearing the list puts the update away as well. The system tab still counts its commits.
    await bell.click();
    await dialog.locator('.notification-center__clear').click();
    await page.locator('.notification-center__confirm-clear').click();
    await row('update').waitFor({ state: 'detached' });
    await close();

    // Files newer than the software in use ask for a reboot before anything else.
    trial.started = 'b'.repeat(40);
    await page.reload();
    await tip.filter({ hasText: t.tip.restart }).waitFor({ state: 'attached' });
    await bell.click();
    await row('restart').getByText(t.restartBody).waitFor();
    await expand('restart');
    await checkAccessibility();
    await row('restart').locator('.notification-result__open').waitFor();
    await close();
    assert.equal(await tip.filter({ hasText: t.tip.restart }).count(), 0);
    trial.started = head;

    if (width === 320) {
      // Only a later snapshot confirms cancellation. Reads persist across reloads.
      trial.readOnly = true;
      Object.assign(trial.jobs.find(job => job.job_id === '8'), { status: 'canceled', updated_at_ms: Date.now() });
      trial.jobs.unshift({ ...initial.jobs.find(job => job.job_id === '8'), job_id: '10', request_id: 'r10', updated_at_ms: Date.now() });
      await page.reload();
      await bell.click();
      await dialog.locator('li[data-job-id="8"][data-status="canceled"]').waitFor();
      assert.equal(await row(6).getAttribute('data-read'), 'true');
      await expand(10);
      assert.equal(await dialog.locator('.notification-center__clear:enabled, .notification-result__cancel:enabled').count(), 0);
      await close();
    }
    assert.deepEqual(trial.writes, [cancel, clear, clear]);
  } finally {
    loading.resolve();
    await page.unroute(api, respond);
  }
}
