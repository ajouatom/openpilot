import { createEffect, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities, type GitBranch, type GitChange, type GitCommit, type GitOutcome,
  type GitResult, type HistoryPage, type HistoryRequest, type paths, type UpdateReport, type UpdateState } from '@carrot/protocol';

const statusPath = '/api/v1/system/update' satisfies keyof paths;
const reconcilePath = `${statusPath}?after_change=true` as const;
const checkPath = '/api/v1/system/update/check' satisfies keyof paths;
const applyPath = '/api/v1/system/update/apply' satisfies keyof paths;
const historyPath = '/api/v1/system/update/history' satisfies keyof paths;
const states: UpdateState[] = ['current', 'available', 'ahead', 'diverged', 'detached', 'no_upstream', 'offline', 'incomplete'];
const outcomes: GitOutcome[] = ['applied', 'unchanged', 'busy', 'dirty', 'conflict', 'diverged', 'offline', 'incomplete', 'failed', 'unknown'];

const hash = (s: string) => typeof s === 'string' && /^(?:[a-f0-9]{40}|[a-f0-9]{64})$/.test(s);
const commit = (item: GitCommit) => item && hash(item.hash) && typeof item.message === 'string'
  && typeof item.committed_at === 'string' && /^\d{4}-\d{2}-\d{2}T/.test(item.committed_at)
  && Number.isFinite(Date.parse(item.committed_at));
const branch = (item: GitBranch) => item && hash(item.hash) && typeof item.name === 'string' && item.name.trim();

function validReport(data: UpdateReport) {
  return states.includes(data?.state) && hash(data.head) && (data.target == null || hash(data.target))
    && [data.version, data.target_version, data.branch, data.upstream].every(s => s == null || typeof s === 'string')
    && [data.checked_at, data.pending_count].every(n => n == null || (Number.isSafeInteger(n) && n >= 0))
    && typeof data.shallow === 'boolean' && Array.isArray(data.branches) && data.branches.every(branch)
    && (data.local_branches == null || (Array.isArray(data.local_branches) && data.local_branches.every(branch)))
    && Array.isArray(data.history) && data.history.every(commit) && Array.isArray(data.changes) && data.changes.every(commit);
}

export class HistoryConflict extends Error {}

async function request<T>(path: keyof paths | typeof reconcilePath, controller: AbortController, ms: number, body?: GitChange | HistoryRequest): Promise<T> {
  const timeout = window.setTimeout(() => controller.abort(), ms);
  try {
    const response = await fetch(path, {
      method: path === statusPath || path === reconcilePath ? 'GET' : 'POST',
      mode: 'same-origin', credentials: 'omit', redirect: 'error',
      cache: 'no-store', referrerPolicy: 'no-referrer', signal: controller.signal,
      ...(body && { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
    });
    if (path === historyPath && response.status === 409) throw new HistoryConflict();
    if (!response.ok) throw new Error('Update request failed');
    const data = await response.json();
    controller.signal.throwIfAborted();
    return data;
  } finally {
    window.clearTimeout(timeout);
  }
}

export type Selection = Omit<GitChange, 'key'>;

export function createUpdateSource(features: () => Capabilities | undefined) {
  const [report, setReport] = createSignal<UpdateReport>();
  const [busy, setBusy] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [outcome, setOutcome] = createSignal<GitOutcome | 'applying'>();
  const supported = () => supportsFeature(features(), 'update_status');
  const canCheck = () => supportsFeature(features(), 'check_update');
  const canApply = () => supportsFeature(features(), 'apply_update');
  const paged = () => supportsFeature(features(), 'commit_history');
  const state = () => !supported() ? 'unsupported' : failed() ? 'error' : report()?.state ?? 'loading';
  const count = () => state() === 'available' || state() === 'diverged' ? report()?.pending_count ?? 0 : 0;
  let active: AbortController | undefined;

  async function history(params: HistoryRequest, controller: AbortController) {
    if (!paged() || params.head !== report()?.head) throw new HistoryConflict();
    const page = await request<HistoryPage>(historyPath, controller, 30_000, params);
    const next = page.next_offset;
    if (!Array.isArray(page.commits) || !page.commits.every(commit) || typeof page.shallow !== 'boolean'
      || (next != null && (!Number.isSafeInteger(next) || next <= params.offset || !page.commits.length))
      || (page.next_cursor != null && (next == null || typeof page.next_cursor !== 'string'
        || !/^[a-f0-9]{64}$/.test(page.next_cursor)))) throw new Error('Invalid history');
    if (params.head !== report()?.head || page.shallow !== report()?.shallow
      || (params.cursor && next != null && !page.next_cursor)) throw new HistoryConflict();
    return page;
  }

  async function load(remote: boolean, result?: GitOutcome, expected?: GitResult) {
    if (active || !supported() || (remote && !canCheck())) return;
    const controller = active = new AbortController();
    setBusy(true);
    if (!result) setOutcome(undefined);
    if (!remote && !result) setFailed(false);
    try {
      // Ordinary status reads bypass the writer. A lost write reply needs a barrier.
      const path = result === 'unknown' ? reconcilePath : remote ? checkPath : statusPath;
      const timeout = path === reconcilePath ? 180_000 : remote ? 30_000 : 10_000;
      const data = await request<UpdateReport>(path, controller, timeout);
      if (!validReport(data)) throw new Error('Invalid update report');
      if (active === controller) {
        if (expected && (data.head !== expected.head || data.branch !== expected.branch)
          && (result === 'applied' || result === 'unchanged')) result = 'unknown';
        setReport(data);
        setFailed(false);
        return data;
      }
    } catch {
      // Keep the previous history accessible, but never offer writes against a stale head.
      if (active === controller) {
        setFailed(true);
        if (result === 'applied' || result === 'unchanged') result = 'unknown';
      }
    } finally {
      if (active === controller) {
        active = undefined;
        setOutcome(result);
        setBusy(false);
      }
    }
  }

  async function apply(selection: Selection) {
    const data = report();
    if (active || !canApply() || !data || failed() || selection.head !== data.head || selection.branch !== data.branch) return;
    const controller = active = new AbortController();
    setBusy(true);
    setOutcome('applying');
    let result: GitOutcome = 'unknown';
    let response: GitResult | undefined;
    try {
      const key = Array.from(crypto.getRandomValues(new Uint8Array(8)), byte => byte.toString(16).padStart(2, '0')).join('');
      response = await request<GitResult>(applyPath, controller, 180_000, { ...selection, key });
      if (outcomes.includes(response.outcome)) result = response.outcome;
      if ((result === 'applied' || result === 'unchanged') && response.head !== selection.target) result = 'unknown';
    } catch {
      // A lost reply cannot tell us whether the checkout finished. Never replay a write.
    } finally {
      if (active === controller) {
        active = undefined;
        await load(false, result, response);
      }
    }
  }

  // The shell and details share a local read. Only an explicit action contacts the remote.
  createEffect(features, () => {
    setReport(undefined);
    setFailed(false);
    setBusy(false);
    setOutcome(undefined);
    void load(false);
    return () => {
      active?.abort();
      active = undefined;
    };
  });

  return { report, busy, state, count, canCheck, canApply, outcome, apply, paged, history,
    retry: () => load(false), check: () => void load(true) };
}

export type UpdateSource = ReturnType<typeof createUpdateSource>;
