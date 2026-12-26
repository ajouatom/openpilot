import { count, object, text } from './guards.ts';
import type { Job, JobSnapshot } from './index.ts';
import { jobKinds, jobStatuses } from './schema.ts';

const commit = (value: unknown) => typeof value === 'string' && /^[0-9a-f]{4,40}$/i.test(value);

// The server may report all outcomes before the worker finishes.
function validProgress(status: Job['status'], total: number, succeeded: number, failed: number): boolean {
  switch (status) {
    case 'queued': return succeeded + failed === 0;
    case 'succeeded': return succeeded === total;
    case 'failed': return failed === total;
    case 'partial_failure': return succeeded > 0 && failed > 0 && succeeded + failed === total;
    case 'running':
    case 'cancel_requested':
    case 'cancel_refused':
    case 'canceled':
    case 'interrupted': return true;
  }
}

/** Malformed data returns undefined. A future kind or status makes only this snapshot unreadable (null). */
export function readJobs(value: unknown): JobSnapshot | null | undefined {
  if (!object(value) || !Array.isArray(value.jobs)) return undefined;
  const ids = new Set<string>();
  let supported = true;
  for (const job of value.jobs) {
    if (!object(job) || !text(job.job_id) || ids.has(job.job_id) || !text(job.request_id)
      || typeof job.cancelable !== 'boolean' || !text(job.kind) || !text(job.status)
      || !count(job.total) || job.total === 0 || job.total > 0xffff_ffff
      || !count(job.failed) || !count(job.succeeded) || job.succeeded + job.failed > job.total
      || !count(job.created_at_ms) || !count(job.updated_at_ms) || job.created_at_ms > job.updated_at_ms
      || !Number.isFinite(new Date(job.updated_at_ms).getTime())) return undefined;
    if (job.notice !== undefined) {
      const notice = job.notice;
      if (!object(notice) || !text(notice.action) || job.kind !== 'diagnostics' || job.status !== 'succeeded' || job.total !== 1)
        return undefined;
      if (notice.action !== 'settings_copied') supported = false;
      else if (!count(notice.count) || !notice.count || notice.count > 0xffff_ffff) return undefined;
    }
    if (job.git !== undefined) {
      const git = job.git;
      if (!object(git) || !text(git.action) || !text(git.outcome) || job.kind !== 'git_update'
        || !commit(git.head) || !commit(git.target)) return undefined;
    }
    ids.add(job.job_id);
    const status = jobStatuses.find(s => s === job.status);
    if (!status || !jobKinds.some(k => k === job.kind)) supported = false;
    if (status && ((job.cancelable && status !== 'running' && !(status === 'queued' && job.kind === 'log_upload'))
      || !validProgress(status, job.total, job.succeeded, job.failed))) return undefined;
  }
  return supported ? value as JobSnapshot : null;
}
