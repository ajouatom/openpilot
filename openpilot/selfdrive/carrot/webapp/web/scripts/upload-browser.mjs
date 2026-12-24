import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { checkAccessibility } from './accessibility.mjs';

function job(job_id, status, total, succeeded = 0, failed = 0) {
  return {
    job_id, request_id: 'r' + job_id, kind: 'log_upload', status, cancelable: status === 'running',
    total, succeeded, failed, created_at_ms: 1797652800000, updated_at_ms: 1797652801000,
  };
}

export async function checkUploads(page, api, card, check, route) {
  const target = new URL(api).origin;
  assert.match(target, /^http:\/\/127\.0\.0\.1:\d+$/);
  const pattern = url => url.origin === target && /^\/api\/v1\/(logs\/upload(?:\/|$)|jobs(?:\/[^/]+\/cancel)?$)/.test(url.pathname);
  const selected = { route, revision: 'b01dcafe01234567', all: false, ids: ['0', '2'], include_all: false };
  const recent = { recent: 5, include_all: false };
  const segment = index => route + '--' + index;
  const previews = [], writes = [], keys = new Set();
  const transfers = [];
  let finish = false, canceled = false;
  const respond = request => {
    const req = request.request();
    const path = req.url().slice((target + '/api/v1/').length);
    if (req.method() === 'GET') {
      if (path === 'jobs') return request.fulfill({ json: { jobs: transfers } });
      const segments = [0, 2].map(index => ({ segment: segment(index), files: 2, bytes: 4096, names: ['qcamera.ts', 'rlog.zst'] }));
      const details = {
        'logs/upload/71': finish
          ? { job: job('71', 'partial_failure', 2, 1, 1), bytes: 4096, total_bytes: 8192,
            failed: [segment(2)], retryable: true, completed: false }
          : { job: job('71', 'running', 2, 1), bytes: 4096, bytes_per_second: 2048, total_bytes: 8192 },
        'logs/upload/72': { job: job('72', 'succeeded', 1, 1), bytes: 4096, total_bytes: 4096,
          completed: true, notified: false },
        'logs/upload/73': { job: job('73', canceled ? 'canceled' : 'running', 5), bytes: 0, total_bytes: 10240 },
      }[path];
      assert.ok(details, path);
      return request.fulfill({ json: { target, failed: [], retryable: false, include_all: true, segments, ...details } });
    }
    assert.equal(req.method(), 'POST');
    if (path === 'logs/upload/preview') {
      const selection = req.postDataJSON();
      previews.push(selection);
      const ids = selection.recent ? [42, 41, 40, 39, 38].slice(0, selection.recent) : [0, 2];
      const files = selection.include_all ? 4 : 2;
      const segments = ids.map(index => ({ segment: segment(index), files, bytes: files * 1024,
        names: ['qcamera.ts', 'rlog.zst', 'ecamera.hevc', 'fcamera.hevc'].slice(0, files) }));
      const file_counts = { qcamera: ids.length, rlog: ids.length, other: (files - 2) * ids.length };
      return request.fulfill({ json: { stamp: String(previews.length).repeat(64), target, segments, file_counts } });
    }
    writes.push(path);
    if (path === 'jobs/73/cancel') {
      assert.equal(req.postData(), null);
      canceled = true;
      return request.fulfill({ status: 202, json: job('73', 'cancel_requested', 5) });
    }
    const { key, ...body } = req.postDataJSON();
    assert.match(key, /^[0-9a-f]{16}$/);
    assert.ok(!keys.has(key));
    keys.add(key);
    if (path === 'logs/upload/71/retry') {
      assert.deepEqual(body, {});
      transfers.unshift(job('72', 'queued', 1));
      return request.fulfill({ status: 202, json: transfers[0] });
    }
    assert.equal(path, 'logs/upload');
    const first = writes.length === 1;
    assert.deepEqual(body, first
      ? { selection: { ...selected, include_all: true }, stamp: '2'.repeat(64) }
      : { selection: recent, stamp: '3'.repeat(64) });
    transfers.unshift(first ? job('71', 'queued', 2) : job('73', 'queued', 5));
    return request.fulfill({ status: 202, json: transfers[0] });
  };

  const dialog = page.locator('dialog.log-send');
  const send = dialog.locator('.cw-dialog__foot .cw-btn--primary');
  const summary = dialog.locator('.log-send__summary');
  const history = page.locator('dialog.log-jobs');
  const toast = page.locator('.cw-toast[data-open=true]');
  const status = (id, state) => history.locator(`.log-job[data-upload-id="${id}"][data-status="${state}"]`);
  const command = async name => {
    await page.locator('.logs-tools .cw-action-menu__trigger').click();
    await page.getByRole('menuitem', { name }).click();
  };
  const open = async () => {
    await command(/^(전송 기록|Transfers|传输记录)$/);
    await history.waitFor();
  };
  const close = async () => {
    await page.keyboard.press('Escape');
    await history.waitFor({ state: 'detached' });
  };
  const inspect = async name => {
    await checkAccessibility(page);
    assert.ok(await page.locator('dialog.log-send, dialog.log-jobs').evaluate(el => [el, el.querySelector('.cw-dialog__body'), el.querySelector('.cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'upload dialog horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'), animations: 'disabled',
    });
  };
  await page.route(pattern, respond);
  try {
    await open();
    assert.equal(await history.locator('.log-job').count(), 0);
    await close();
    await check(0).setChecked(true);
    await check(2).press('Space');
    await card.locator('button.logs-selection__send').click();
    await summary.waitFor();
    assert.deepEqual(previews, [selected]);
    assert.equal(await dialog.locator('.log-send__server bdi').textContent(), target);
    await dialog.locator('.log-send__scope input[value=all]').press('Space');
    await summary.filter({ hasText: '8.0 KB' }).waitFor();
    assert.ok(await summary.evaluate(el => {
      const body = el.closest('.cw-dialog__body').getBoundingClientRect();
      const line = el.getBoundingClientRect();
      return line.top >= body.top && line.bottom <= body.bottom;
    }), 'the selected files should be visible before sending');
    await inspect('upload-counts');
    await dialog.locator('.log-send__files summary').click();
    assert.deepEqual(await dialog.locator('.log-send__files li bdi').allTextContents(), [segment(0), segment(2)]);
    assert.equal(await dialog.locator('.log-send__files li div').first().textContent(), 'qcamera.ts · rlog.zst · ecamera.hevc · fcamera.hevc');
    assert.deepEqual(previews[1], { ...selected, include_all: true });
    assert.deepEqual(writes, []);
    await inspect('upload');
    await send.click();
    // The device owns an accepted transfer: the dialog and the checks are done, the history follows it.
    await dialog.waitFor({ state: 'detached' });
    await toast.filter({ hasText: new URL(target).host }).waitFor();
    assert.ok(!await check(0).isChecked() && !await check(2).isChecked());
    await page.locator('.logs-tools--busy').waitFor();
    await open();
    const progress = status('71', 'running').getByRole('progressbar');
    assert.equal(await progress.evaluate(el => Number(el.ariaValueNow) / Number(el.ariaValueMax)), 0.5);
    const rate = history.locator('.log-job__line bdi');
    assert.match(await rate.innerText(), /^2\.0 KB\/(초|s|秒)$/);
    await inspect('upload-running');
    finish = true;
    const partial = status('71', 'partial_failure');
    await partial.locator('.log-job__failed summary').click();
    await partial.locator('.log-job__failed').getByText(segment(2), { exact: true }).waitFor();
    assert.deepEqual(await partial.locator('details:not(.log-job__failed) li bdi').allTextContents(), [segment(0), segment(2)]);
    assert.equal(await rate.count(), 0);
    await inspect('upload-failed');
    await partial.locator('.log-job__retry').click();
    const retried = status('72', 'succeeded');
    await retried.locator('[data-notified=false]').waitFor();
    assert.equal(await partial.count(), 1, 'a retry adds a transfer and keeps the earlier result');
    await close();

    await command(/^(최근 5개 구간 전송|Send latest 5 segments|发送最近 5 个片段)$/);
    await summary.waitFor();
    await summary.filter({ hasText: '10.0 KB' }).waitFor();
    assert.deepEqual(previews[2], recent);
    await send.click();
    await dialog.waitFor({ state: 'detached' });
    await open();
    await status('73', 'running').locator('.log-job__cancel').click();
    await status('73', 'canceled').waitFor();
    await close();
    assert.deepEqual(writes, ['logs/upload', 'logs/upload/71/retry', 'logs/upload', 'jobs/73/cancel']);
    await check(0).press('Space');
  } finally {
    await page.unroute(pattern, respond);
  }
}
