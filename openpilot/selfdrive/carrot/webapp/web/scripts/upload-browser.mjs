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
  const pattern = url => url.origin === target && /^\/api\/v1\/(logs\/upload(?:\/|$)|jobs\/[^/]+\/cancel$)/.test(url.pathname);
  const selected = { route, revision: 'b01dcafe01234567', all: false, ids: ['0', '2'], include_all: false };
  const recent = { recent: 5, include_all: false };
  const segment = index => route + '--' + index;
  const previews = [], writes = [], keys = new Set();
  let finish = false, canceled = false;
  const respond = request => {
    const req = request.request();
    const path = req.url().slice((target + '/api/v1/').length);
    if (req.method() === 'GET') {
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
      return request.fulfill({ json: { target, failed: [], retryable: false, ...details } });
    }
    assert.equal(req.method(), 'POST');
    if (path === 'logs/upload/preview') {
      const selection = req.postDataJSON();
      previews.push(selection);
      const ids = selection.recent ? [42, 41, 40, 39, 38].slice(0, selection.recent) : [0, 2];
      const files = selection.include_all ? 4 : 2;
      const segments = ids.map(index => ({ segment: segment(index), files, bytes: files * 1024 }));
      const file_counts = { qcamera: ids.length, rlog: ids.length, other: (files - 2) * ids.length };
      // The first recent preview simulates a server built before the breakdown was added.
      return request.fulfill({ json: { stamp: String(previews.length).repeat(64), target, segments,
        file_counts: selection.recent === 2 ? undefined : file_counts } });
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
      return request.fulfill({ status: 202, json: job('72', 'queued', 1) });
    }
    assert.equal(path, 'logs/upload');
    const first = writes.length === 1;
    assert.deepEqual(body, first
      ? { selection: { ...selected, include_all: true }, stamp: '2'.repeat(64) }
      : { selection: recent, stamp: '4'.repeat(64) });
    return request.fulfill({ status: 202, json: first ? job('71', 'queued', 2) : job('73', 'queued', 5) });
  };

  const dialog = page.locator('dialog.log-send');
  const send = dialog.locator('.cw-dialog__foot .cw-btn--primary');
  const summary = dialog.locator('.log-send__summary');
  const breakdown = dialog.locator('.log-send__brief .cw-supporting-text');
  const status = (id, state) => dialog.locator(`.log-job[data-upload-id="${id}"][data-status="${state}"]`);
  const close = async () => {
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'detached' });
  };
  const inspect = async name => {
    await checkAccessibility(page);
    assert.ok(await dialog.evaluate(el => [el, el.querySelector('.cw-dialog__body'), el.querySelector('.cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), 'upload dialog horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + page.viewportSize().width + '.png'), animations: 'disabled',
    });
  };
  await page.route(pattern, respond);
  try {
    await check(2).press('Space');
    await card.locator('button.logs-selection__upload').click();
    await summary.waitFor();
    assert.deepEqual(previews, [selected]);
    assert.deepEqual((await breakdown.innerText()).match(/\d+/g), ['2', '2', '0']);
    assert.equal(await dialog.locator('.log-send__server bdi').textContent(), target);
    await dialog.locator('.log-send__scope input[value=all]').press('Space');
    await summary.filter({ hasText: '8 KiB' }).waitFor();
    assert.deepEqual((await breakdown.innerText()).match(/\d+/g), ['2', '2', '4']);
    assert.ok(await breakdown.evaluate(el => {
      const body = el.closest('.cw-dialog__body').getBoundingClientRect();
      const line = el.getBoundingClientRect();
      return line.top >= body.top && line.bottom <= body.bottom;
    }), 'selected file counts should be visible before sending');
    await inspect('upload-counts');
    await dialog.locator('.log-send__files summary').click();
    assert.deepEqual(await dialog.locator('.log-send__files li bdi').allTextContents(), [segment(0), segment(2)]);
    assert.deepEqual(previews[1], { ...selected, include_all: true });
    assert.deepEqual(writes, []);
    await inspect('upload');
    await send.click();
    const progress = status('71', 'running').getByRole('progressbar');
    assert.equal(await progress.evaluate(el => Number(el.ariaValueNow) / Number(el.ariaValueMax)), 0.5);
    const rate = dialog.locator('.log-job__line bdi');
    assert.match(await rate.innerText(), /^2 KiB\/(초|s|秒)$/);
    await inspect('upload-running');
    finish = true;
    const partial = status('71', 'partial_failure');
    await partial.locator('.log-job__failed summary').click();
    await partial.getByText(segment(2), { exact: true }).waitFor();
    assert.equal(await rate.count(), 0);
    await inspect('upload-failed');
    await partial.locator('.log-job__retry').click();
    const retried = status('72', 'succeeded');
    await retried.locator('[data-completed=true]').waitFor();
    await retried.locator('[data-notified=false]').waitFor();
    await close();
    await check(2).press('Space');

    await page.locator('.logs-tools .cw-action-menu__trigger').click();
    await page.getByRole('menuitem', { name: /^(최근 구간 전송|Send recent segments|发送最近的片段)$/ }).click();
    await summary.waitFor();
    assert.deepEqual(previews[2], { recent: 2, include_all: false });
    assert.equal(await breakdown.count(), 0);
    await dialog.locator('.log-send__recent').getByRole('button', { name: '5', exact: true }).click();
    await summary.filter({ hasText: '10 KiB' }).waitFor();
    assert.deepEqual(previews[3], recent);
    assert.deepEqual((await breakdown.innerText()).match(/\d+/g), ['5', '5', '0']);
    await send.click();
    await status('73', 'running').locator('.log-job__cancel').click();
    await status('73', 'canceled').waitFor();
    await close();
    assert.deepEqual(writes, ['logs/upload', 'logs/upload/71/retry', 'logs/upload', 'jobs/73/cancel']);
    assert.ok(await check(0).isChecked() && !(await check(2).isChecked()));
  } finally {
    await page.unroute(pattern, respond);
  }
}
