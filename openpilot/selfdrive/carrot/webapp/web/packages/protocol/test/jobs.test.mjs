import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { readJobs } from '@carrot/protocol';

const snapshot = JSON.parse(readFileSync(new URL('../../../../schemas/fixtures/jobs.json', import.meta.url)));
const running = snapshot.jobs.find(job => job.status === 'running');
const read = changes => readJobs({ jobs: [{ ...running, ...changes }] });

test('history retains the server order and confirmed outcomes, including progress before completion', () => {
  assert.equal(readJobs(snapshot), snapshot);
  assert.deepEqual(readJobs({ jobs: [] }), { jobs: [] });
  assert.ok(read({ kind: 'log_upload', status: 'queued', succeeded: 0, failed: 0, cancelable: true }));
  assert.ok(read({ succeeded: running.total, cancelable: false }));
  assert.ok(read({ status: 'interrupted', cancelable: false }));
  assert.ok(read({ total: 0xffff_ffff }));
});

test('invalid identifiers, dates, counts and lifecycle combinations invalidate the whole snapshot', () => {
  assert.equal(readJobs({ jobs: [running, running] }), undefined);
  for (const changes of [
    { job_id: ' ' }, { request_id: '' }, { created_at_ms: -1 }, { created_at_ms: running.updated_at_ms + 1 },
    { updated_at_ms: Number.MAX_SAFE_INTEGER }, { total: 0, succeeded: 0 }, { total: 2 ** 32 },
    { failed: -1 }, { succeeded: 0.5 }, { failed: running.total }, { cancelable: 1 },
    { status: 'queued', cancelable: false }, { status: 'succeeded', cancelable: false },
    { status: 'failed', cancelable: false, failed: 1 }, { status: 'partial_failure', cancelable: false },
    { status: 'partial_failure', cancelable: false, succeeded: running.total },
  ]) assert.equal(read(changes), undefined, JSON.stringify(changes));
  for (const job of snapshot.jobs.filter(job => job.status !== 'running'))
    assert.equal(readJobs({ jobs: [{ ...job, cancelable: true }] }), undefined, job.status);
});

test('future enum values hide history without masking malformed rows', () => {
  assert.equal(read({ status: 'future' }), null);
  assert.equal(read({ kind: 'future' }), null);
  assert.equal(readJobs({ jobs: [{ ...running, status: 'future' }, {}] }), undefined);
});

test('git detail belongs to a git job and only carries commits', () => {
  const git = { action: 'install', outcome: 'offline', head: '04c3bc808', target: '1f2e3d4c5' };
  const item = { kind: 'git_update', status: 'failed', total: 1, succeeded: 0, failed: 1, cancelable: false, git };
  assert.ok(read(item));
  assert.ok(read({ ...item, git: { ...git, outcome: 'later' } }), 'an unknown reason must not hide the history');
  for (const change of [{ head: '' }, { target: 'main; rm' }, { outcome: 3 }, { action: '' }])
    assert.equal(read({ ...item, git: { ...git, ...change } }), undefined, JSON.stringify(change));
  assert.equal(read({ ...item, kind: 'diagnostics' }), undefined);
});

test('copy notices are completed counts and never raw clipboard text', () => {
  const notice = { action: 'settings_copied', count: 42 };
  const item = { kind: 'diagnostics', status: 'succeeded', succeeded: 1, total: 1, failed: 0, cancelable: false, notice };
  assert.ok(read(item));
  assert.equal(read({ ...item, notice: { ...notice, count: 0 } }), undefined);
  assert.equal(read({ ...item, kind: 'git_update' }), undefined);
  assert.equal(read({ ...item, notice: { action: 'later' } }), null);
});
