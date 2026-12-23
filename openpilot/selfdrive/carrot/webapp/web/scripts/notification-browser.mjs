import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import initial from '../../schemas/fixtures/jobs.json' with { type: 'json' };
import { labels } from '../apps/web/src/device/notifications/labels.ts';

const path = '/api/v1/jobs';
const cancel = 'POST ' + path + '/8/cancel';
const longId = 'job-' + 'a'.repeat(96);
const clear = 'DELETE ' + path + '/finished';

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
    jobs, writes: [], readOnly: false, unavailable: false,
    async respond(route) {
      const request = route.request();
      const { pathname, search } = new URL(request.url());
      if (request.method() === 'GET') {
        if (pathname === '/api/v1/capabilities') {
          // Exercise the HTTP fallback without changing other pages' real stream capabilities.
          const data = await (await route.fetch()).json();
          data.supported_features = ['capabilities', 'system_status', 'update_status', 'list_jobs', 'get_job'];
          if (!this.readOnly) data.supported_features.push('cancel_job', 'clear_finished_jobs');
          return route.fulfill({ json: data });
        }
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
    await page.goBack();
    await row(5).locator('.notification-center__toggle[aria-expanded="true"]').waitFor();
    await result.waitFor();
    await row(5).locator('.notification-center__toggle:focus').waitFor();
    const assistant = initial.jobs.find(job => job.kind === 'assistant_tools').job_id;
    await expand(assistant);
    await row(assistant).getByText(t.kind.assistant_tools, { exact: true }).waitFor();
    await row(assistant).locator('.notification-result__open').click();
    await page.waitForURL(base + '/system/diagnostics/assistant');
    await page.locator('main [data-route-back]').click();
    await row(assistant).locator('.notification-center__toggle[aria-expanded=true]:focus').waitFor();
    await expand(longId);
    await row(longId).getByText(t.status.partial_failure).waitFor();
    await row(longId).getByText(t.results(2, 1, 3)).waitFor();
    assert.equal(await row(longId).evaluate(el => el.scrollWidth > el.clientWidth), false);
    await row(longId).locator('.notification-result__open').click();
    await page.waitForURL(base + '/logs');
    await page.locator('main [data-route-back]').click();
    await row(longId).locator('.notification-center__toggle[aria-expanded=true]:focus').waitFor();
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
    assert.deepEqual(trial.writes, [cancel, clear]);
  } finally {
    loading.resolve();
    await page.unroute(api, respond);
  }
}
