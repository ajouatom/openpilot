import { createEffect, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities, type GitBranch, type GitCommit, type paths,
  type UpdateReport, type UpdateState } from '@carrot/protocol';

const statusPath = '/api/v1/system/update' satisfies keyof paths;
const checkPath = '/api/v1/system/update/check' satisfies keyof paths;
const states: UpdateState[] = ['current', 'available', 'ahead', 'diverged', 'detached', 'no_upstream', 'offline', 'incomplete'];

function validReport(data: UpdateReport) {
  const hash = (s: string) => typeof s === 'string' && /^(?:[a-f0-9]{40}|[a-f0-9]{64})$/.test(s);
  const commit = (item: GitCommit) => item && hash(item.hash) && typeof item.message === 'string'
    && typeof item.committed_at === 'string' && /^\d{4}-\d{2}-\d{2}T/.test(item.committed_at)
    && Number.isFinite(Date.parse(item.committed_at));
  const branch = (item: GitBranch) => item && hash(item.hash) && typeof item.name === 'string' && item.name.trim();
  return states.includes(data?.state) && hash(data.head) && (data.target == null || hash(data.target))
    && [data.version, data.target_version, data.branch, data.upstream].every(s => s == null || typeof s === 'string')
    && [data.checked_at, data.pending_count].every(n => n == null || (Number.isSafeInteger(n) && n >= 0))
    && typeof data.shallow === 'boolean' && Array.isArray(data.branches) && data.branches.every(branch)
    && Array.isArray(data.history) && data.history.every(commit) && Array.isArray(data.changes) && data.changes.every(commit);
}

export function createUpdateSource(features: () => Capabilities | undefined) {
  const [report, setReport] = createSignal<UpdateReport>();
  const [busy, setBusy] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const supported = () => supportsFeature(features(), 'update_status');
  const canCheck = () => supportsFeature(features(), 'check_update');
  const state = () => !supported() ? 'unsupported' : failed() ? 'error' : report()?.state ?? 'loading';
  const count = () => state() === 'available' || state() === 'diverged' ? report()?.pending_count ?? 0 : 0;
  let active: AbortController | undefined;

  async function load(remote: boolean) {
    if (active || !supported() || (remote && !canCheck())) return;
    const request = new AbortController();
    active = request;
    setBusy(true);
    if (!remote) setFailed(false);
    const timeout = window.setTimeout(() => request.abort(), remote ? 30_000 : 10_000);
    try {
      const response = await fetch(remote ? checkPath : statusPath, {
        method: remote ? 'POST' : 'GET', mode: 'same-origin', credentials: 'omit', redirect: 'error',
        cache: 'no-store', referrerPolicy: 'no-referrer', signal: request.signal,
      });
      if (!response.ok) throw new Error('Update query failed');
      const data: UpdateReport = await response.json();
      request.signal.throwIfAborted();
      if (!validReport(data)) throw new Error('Invalid update report');
      setReport(data);
      setFailed(false);
    } catch {
      // A failed recheck must leave local history accessible without advertising a stale count.
      if (active === request) setFailed(true);
    } finally {
      window.clearTimeout(timeout);
      if (active === request) {
        active = undefined;
        setBusy(false);
      }
    }
  }

  // The shell and details share a local read. Only an explicit action contacts the remote.
  createEffect(features, () => {
    setReport(undefined);
    setFailed(false);
    setBusy(false);
    void load(false);
    return () => {
      active?.abort();
      active = undefined;
    };
  });

  return { report, busy, state, count, canCheck, retry: () => void load(false), check: () => void load(true) };
}

export type UpdateSource = ReturnType<typeof createUpdateSource>;
