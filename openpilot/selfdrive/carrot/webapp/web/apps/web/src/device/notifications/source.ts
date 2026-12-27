import { createEffect, createMemo, createSignal, onCleanup } from 'solid-js';
import { apiJson, readJobs, supportsFeature, type Capabilities, type Job, type JobSnapshot } from '@carrot/protocol';
import type { DeviceStream } from '../stream';
import type { News } from './news';
import { createReceipts, jobReceipt } from './receipts';

export function active(job: Job) {
  return ['queued', 'running', 'cancel_requested', 'cancel_refused'].includes(job.status);
}

export function createJobInbox(features: () => Capabilities | undefined, stream: DeviceStream, open: () => boolean,
  current: () => readonly News[], onGitFinished: () => void) {
  const supported = () => supportsFeature(features(), 'list_jobs');
  const canCancel = () => supportsFeature(features(), 'cancel_job');
  const canReadUpload = () => supportsFeature(features(), 'read_log_upload');
  const canRetryUpload = () => supportsFeature(features(), 'retry_log_upload');
  const canClear = () => supportsFeature(features(), 'clear_finished_jobs');
  const [snapshot, setSnapshot] = createSignal<JobSnapshot>();
  const [failed, setFailed] = createSignal(false);
  const [actionError, setActionError] = createSignal<'cancelError' | 'clearError'>();
  const [busy, setBusy] = createSignal(false);
  const entries = createMemo(() => new Map(snapshot()?.jobs.map(job => [job.job_id, job])));
  const ids = createMemo(() => [...entries().keys()]);
  const receipts = createReceipts();
  const read = (job: Job) => receipts.has(jobReceipt(job));
  const newsKey = (item: News, mark: 'read' | 'cleared') => item.id.replace(':', '-' + mark + ':');
  const news = createMemo(() => current().filter(item => !receipts.has(newsKey(item, 'cleared'))));
  const newsRead = (item: News) => receipts.has(newsKey(item, 'read'));
  const unread = createMemo(() => (snapshot()?.jobs.filter(job => !read(job)).length ?? 0) + news().filter(item => !newsRead(item)).length);
  const live = createMemo(() => stream()?.jobs);
  let reading: AbortController | undefined;
  let writing: AbortController | undefined;

  function publish(data: JobSnapshot) {
    // A completed job may come from another tab. Re-read Git instead of inferring HEAD from its receipt.
    const previous = snapshot() && entries();
    if (previous && data.jobs.some(job => job.kind === 'git_update' && !active(job)
      && previous.get(job.job_id)?.status !== job.status)) onGitFinished();
    setSnapshot(data);
    setFailed(false);
  }

  async function refresh() {
    if (!supported() || document.hidden) return;
    reading?.abort();
    const request = reading = new AbortController();
    try {
      const next = readJobs(await apiJson('get', '/api/v1/jobs', { signal: request.signal }));
      if (!next) throw new Error('Unreadable job history');
      if (reading === request) publish(next);
    } catch {
      if (reading === request) setFailed(true);
    } finally {
      if (reading === request) reading = undefined;
    }
  }

  createEffect(features, () => {
    setSnapshot(undefined);
    setFailed(false);
    setActionError(undefined);
    setBusy(false);
    return () => {
      reading?.abort();
      reading = undefined;
      writing?.abort();
      writing = undefined;
    };
  });

  // Snapshot events supersede outstanding reads. Sensor samples never poll the job list.
  createEffect(live, data => {
    if (!data || !supported()) return;
    reading?.abort();
    reading = undefined;
    publish(data);
  });
  createEffect(() => ({ caps: features(), streaming: !!live(), visible: open() }), ({ caps, streaming, visible }) => {
    if (streaming || !supportsFeature(caps, 'list_jobs')) return;
    const resume = () => { if (!document.hidden) void refresh(); };
    resume();
    document.addEventListener('visibilitychange', resume);
    const timer = visible ? window.setInterval(() => {
      if (!reading && !writing && !failed()) void refresh();
    }, 5000) : undefined;
    return () => {
      window.clearInterval(timer);
      document.removeEventListener('visibilitychange', resume);
      reading?.abort();
      reading = undefined;
    };
  });
  onCleanup(() => { reading?.abort(); writing?.abort(); });

  async function change(job?: Job) {
    if (writing || failed() || !snapshot() || !supported()) return false;
    if (job ? !canCancel() || !entries().get(job.job_id)?.cancelable
      : !canClear() || !snapshot()!.jobs.some(item => !active(item))) return false;
    setBusy(true);
    setActionError(undefined);
    const request = writing = new AbortController();
    const signal = request.signal;
    let accepted = false;
    try {
      if (job) {
        const result = await apiJson('post', '/api/v1/jobs/{job_id}/cancel', {
          path: { job_id: job.job_id }, expectedStatus: 202, signal,
        });
        const pending = readJobs({ jobs: [result] })?.jobs[0];
        if (pending?.job_id !== job.job_id || pending.status !== 'cancel_requested')
          throw new Error('Invalid cancellation receipt');
      } else {
        await apiJson('delete', '/api/v1/jobs/finished', { expectedStatus: 204, signal });
      }
      accepted = true;
    } catch {
      if (writing === request) setActionError(job ? 'cancelError' : 'clearError');
    } finally {
      // A 202 is not a cancellation result. Never repeat a write after a lost reply.
      if (writing === request) {
        await refresh();
        if (writing === request) {
          writing = undefined;
          setBusy(false);
        }
      }
    }
    return accepted;
  }

  return {
    supported, canCancel, canClear, canReadUpload, canRetryUpload, entries, ids, unread, busy, failed, actionError,
    loaded: () => !!snapshot(), refresh, change, read, news, newsRead,
    mark: (job: Job) => receipts.mark([jobReceipt(job)]),
    markNews: (item: News) => receipts.mark([newsKey(item, 'read')]),
    clearNews: () => { if (news().length) receipts.mark(news().map(item => newsKey(item, 'cleared'))); },
    markAll: () => receipts.mark([...(snapshot()?.jobs ?? []).map(jobReceipt), ...news().map(item => newsKey(item, 'read'))]),
    dismissError: () => setActionError(undefined),
  };
}
export type JobInbox = ReturnType<typeof createJobInbox>;
