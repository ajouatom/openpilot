import { createEffect, createSignal } from 'solid-js';
import { createHistorySession } from './history-session';
import { apiJson, HttpError, supportsFeature, type Capabilities, type GitBranch, type GitChange, type GitCommit, type GitOutcome,
  type GitResult, type HistoryPage, type HistoryRequest, type paths, type UpdateReport, type UpdateState } from '@carrot/protocol';

const statusPath = '/api/v1/system/update' satisfies keyof paths;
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

export type Selection = Omit<GitChange, 'key'>;

function matchesSelection(selection: Selection, response: GitResult) {
  if (response.head !== selection.target) return false;
  if (selection.action === 'restore') return response.branch === null;
  if (!response.branch) return false;
  switch (selection.action) {
    case 'install': return response.branch === selection.branch;
    case 'resume': return response.branch === selection.name;
    case 'switch': return response.branch === selection.name?.match(/^[^/]+\/(.+)$/)?.[1];
  }
}

export function createUpdateSource(features: () => Capabilities | undefined) {
  const [report, setReport] = createSignal<UpdateReport>();
  const [busy, setBusy] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [change, setChange] = createSignal<{
    outcome: GitOutcome | 'applying'; installRecordFailed?: boolean; jobReceiptFailed?: boolean;
  }>();
  const supported = () => supportsFeature(features(), 'update_status');
  const canCheck = () => supportsFeature(features(), 'check_update');
  const canApply = () => supportsFeature(features(), 'apply_update');
  const paged = () => supportsFeature(features(), 'commit_history');
  const state = () => !supported() ? 'unsupported' : failed() ? 'error' : report()?.state ?? 'loading';
  const historySession = createHistorySession(report, () => features()?.server_build_id, paged);
  // A diverged remote can have unseen commits but cannot fast-forward this checkout.
  const count = () => {
    const data = report();
    return state() === 'available' && data?.branch && data.upstream && data.target && data.target !== data.head
      ? data.pending_count ?? 0 : 0;
  };
  let active: AbortController | undefined;
  let refreshPending = false;

  async function history(params: HistoryRequest, controller: AbortController) {
    if (!paged() || params.head !== report()?.head) throw new HistoryConflict();
    let page: HistoryPage;
    try {
      page = await apiJson('post', historyPath, { signal: controller.signal, body: params, timeoutMs: 30_000 });
    } catch (error) {
      if (error instanceof HttpError && error.status === 409) throw new HistoryConflict();
      throw error;
    }
    const next = page.next_offset;
    if (!Array.isArray(page.commits) || !page.commits.every(commit) || typeof page.shallow !== 'boolean'
      || (next != null && (!Number.isSafeInteger(next) || next <= params.offset || !page.commits.length))
      || (page.next_cursor != null && (next == null || typeof page.next_cursor !== 'string'
        || !/^[a-f0-9]{64}$/.test(page.next_cursor)))) throw new Error('Invalid history');
    if (params.head !== report()?.head || page.shallow !== report()?.shallow
      || (params.cursor && next != null && !page.next_cursor)) throw new HistoryConflict();
    return page;
  }

  async function load(mode: 'read' | 'check' | 'refresh', result?: GitOutcome, expected?: GitResult) {
    const remote = mode === 'check';
    const background = mode === 'refresh';
    if (active || !supported() || (remote && !canCheck())) return;
    const controller = active = new AbortController();
    setBusy(true);
    if (!result && !background) setChange(undefined);
    try {
      // Ordinary status reads bypass the writer. A lost write reply needs a barrier.
      const { signal } = controller;
      const data = result === 'unknown'
        ? await apiJson('get', statusPath, { signal, query: { after_change: true }, timeoutMs: 180_000 })
        : remote ? await apiJson('post', checkPath, { signal, timeoutMs: 30_000 })
          : await apiJson('get', statusPath, { signal, timeoutMs: 10_000 });
      if (!validReport(data)) throw new Error('Invalid update report');
      if (active === controller) {
        if (expected && (data.head !== expected.head || data.branch !== expected.branch)
          && (result === 'applied' || result === 'unchanged')) result = 'unknown';
        if (background && (report()?.head !== data.head || report()?.branch !== data.branch)) setChange(undefined);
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
        if (result) setChange({
          outcome: result,
          installRecordFailed: expected?.install_record === 'failed',
          jobReceiptFailed: expected?.job_receipt === 'failed',
        });
        setBusy(false);
        if (refreshPending) refresh();
      }
    }
  }

  function matchesReport(selection: Selection) {
    const data = report();
    if (!canApply() || !data || failed() || selection.head !== data.head || selection.branch !== data.branch) return false;
    if (selection.action === 'install') {
      return count() > 0 && data.checked_at != null && data.target === selection.target && data.upstream === selection.name;
    }
    if (selection.action === 'restore') return true;
    const refs = selection.action === 'resume' ? data.local_branches : data.branches;
    return !!refs?.some(ref => ref.name === selection.name && ref.hash === selection.target);
  }

  async function apply(selection: Selection) {
    if (active || !matchesReport(selection)) return;
    const controller = active = new AbortController();
    setBusy(true);
    setChange({ outcome: 'applying' });
    let result: GitOutcome = 'unknown';
    let response: GitResult | undefined;
    try {
      const key = Array.from(crypto.getRandomValues(new Uint8Array(8)), byte => byte.toString(16).padStart(2, '0')).join('');
      response = await apiJson('post', applyPath, { signal: controller.signal, body: { ...selection, key }, timeoutMs: 180_000 });
      if (outcomes.includes(response.outcome)) result = response.outcome;
      if ((result === 'applied' || result === 'unchanged') && !matchesSelection(selection, response)) result = 'unknown';
    } catch {
      // A lost reply cannot tell us whether the checkout finished. Never replay a write.
    } finally {
      if (active === controller) {
        active = undefined;
        await load('read', result, response);
      }
    }
  }

  function refresh() {
    if (!supported() || document.hidden) return;
    // apply() always re-reads the checkout before releasing its result.
    refreshPending = !!active && change()?.outcome !== 'applying';
    if (!active) void load('refresh');
  }

  // The shell and details share a local read. Only an explicit action contacts the remote.
  createEffect(features, () => {
    setReport(undefined);
    setFailed(false);
    setBusy(false);
    setChange(undefined);
    void load('read');
    document.addEventListener('visibilitychange', refresh);
    return () => {
      document.removeEventListener('visibilitychange', refresh);
      refreshPending = false;
      active?.abort();
      active = undefined;
    };
  });

  return { report, busy, state, count, canCheck, canApply, change, apply, matchesReport, paged, history, historySession, refresh,
    retry: () => load('read'), check: () => void load('check') };
}

export type UpdateSource = ReturnType<typeof createUpdateSource>;
