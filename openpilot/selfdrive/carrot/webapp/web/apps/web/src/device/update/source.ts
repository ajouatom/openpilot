import { createEffect, createSignal } from 'solid-js';
import { createHistorySession } from './history-session';
import { requestRemotes } from './remotes';
import { apiJson, HttpError, supportsFeature, type Capabilities, type GitAction, type GitBranch, type GitChange, type GitCommit, type GitOutcome,
  type GitRemoteChange, type GitRemotes, type GitResult, type GitWorktree, type HistoryPage, type HistoryRequest, type paths, type UpdateReport, type UpdateState } from '@carrot/protocol';

const statusPath = '/api/v1/system/update' satisfies keyof paths;
const checkPath = '/api/v1/system/update/check' satisfies keyof paths;
const applyPath = '/api/v1/system/update/apply' satisfies keyof paths;
const branchesPath = '/api/v1/system/update/branches' satisfies keyof paths;
const worktreePath = '/api/v1/system/update/worktree' satisfies keyof paths;
const historyPath = '/api/v1/system/update/history' satisfies keyof paths;
const states: UpdateState[] = ['current', 'available', 'ahead', 'diverged', 'detached', 'no_upstream', 'offline', 'incomplete'];
const outcomes: GitOutcome[] = ['applied', 'unchanged', 'busy', 'dirty', 'conflict', 'diverged', 'offline', 'incomplete', 'no_space', 'failed', 'unknown'];

const hash = (s: string) => typeof s === 'string' && /^(?:[a-f0-9]{40}|[a-f0-9]{64})$/.test(s);
const commit = (item: GitCommit) => item && hash(item.hash) && typeof item.message === 'string'
  && typeof item.committed_at === 'string' && /^\d{4}-\d{2}-\d{2}T/.test(item.committed_at)
  && Number.isFinite(Date.parse(item.committed_at));
const branch = (item: GitBranch) => item && hash(item.hash) && typeof item.name === 'string' && item.name.trim()
  && (item.upstream == null || typeof item.upstream === 'string');

function validReport(data: UpdateReport) {
  return states.includes(data?.state) && hash(data.head) && (data.target == null || hash(data.target))
    && [data.version, data.target_version, data.branch, data.upstream].every(s => s == null || typeof s === 'string')
    && [data.checked_at, data.pending_count, data.local_commits].every(n => n == null || (Number.isSafeInteger(n) && n >= 0))
    && typeof data.shallow === 'boolean' && Array.isArray(data.branches) && data.branches.every(branch)
    && (data.local_branches == null || (Array.isArray(data.local_branches) && data.local_branches.every(branch)))
    && Array.isArray(data.history) && data.history.every(commit) && Array.isArray(data.changes) && data.changes.every(commit);
}

export class HistoryConflict extends Error {}

export type Selection = Omit<GitChange, 'key'>;
export type UpdateChange = {
  action: GitAction; outcome: GitOutcome | 'applying'; installRecordFailed?: boolean; jobReceiptFailed?: boolean;
  /** Trying again needs the user to agree that local changes are saved and replaced. */
  keep?: boolean;
  /** Local changes were saved before they were replaced. */
  kept?: boolean;
  /** What a confirmed installation contained. The next report no longer lists it. */
  installed?: { before: string; after: string; count: number; commits: GitCommit[] };
};
export type RemoteGroup = {
  name: string; url?: string | null; status: 'loading' | 'ready' | 'error'; branches: GitBranch[];
};

function matchesSelection(selection: Selection, response: GitResult) {
  if (response.head !== selection.target) return false;
  if (selection.action === 'restore') return response.branch === null;
  if (selection.action === 'repair' || selection.action === 'cleanup') return response.branch === selection.branch;
  if (!response.branch) return false;
  switch (selection.action) {
    case 'install': return response.branch === selection.branch;
    case 'resume': return response.branch === selection.name;
    case 'recover':
    case 'switch': return response.branch === selection.name?.match(/^[^/]+\/(.+)$/)?.[1];
  }
}

export function createUpdateSource(features: () => Capabilities | undefined) {
  const [report, setReport] = createSignal<UpdateReport>();
  const [busy, setBusy] = createSignal(false);
  const [checking, setChecking] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [cancelled, setCancelled] = createSignal(false);
  const [change, setChange] = createSignal<UpdateChange>();
  const supported = () => supportsFeature(features(), 'update_status');
  const canCheck = () => supportsFeature(features(), 'check_update');
  const canApply = () => supportsFeature(features(), 'apply_update');
  const canListRemotes = () => supportsFeature(features(), 'update_remotes');
  const canSaveRemote = () => supportsFeature(features(), 'save_update_remote');
  const canBrowseRemote = () => supportsFeature(features(), 'remote_branches');
  const canReadWorktree = () => supportsFeature(features(), 'update_worktree');
  const [remotes, setRemotes] = createSignal<GitRemotes>();
  const [groups, setGroups] = createSignal<RemoteGroup[]>();
  let savingRemote: Promise<GitRemotes> | undefined;
  const paged = () => supportsFeature(features(), 'commit_history');
  const state = () => !supported() ? 'unsupported' : failed() ? 'error' : report()?.state ?? 'loading';
  /** The log of the commit in use. The report leaves it out where history comes in pages. */
  const [log, setLog] = createSignal<{ head: string; message: string }>();
  const installedLog = () => {
    const head = report()?.head;
    return report()?.history.find(item => item.hash === head)?.message ?? (log()?.head === head ? log()?.message : undefined);
  };
  const historySession = createHistorySession(report, () => features()?.server_build_id, paged);
  const [worktree, setWorktree] = createSignal<GitWorktree | 'error'>();
  /** Only offer a normal install for a forward update. */
  const pending = () => {
    const data = report();
    return !!(data?.branch && data.upstream && data.target && data.target !== data.head)
      && state() === 'available';
  };
  // Only new commits that install without a question are announced.
  const count = () => {
    const data = report();
    return state() === 'available' && data?.branch && data.upstream && data.target && data.target !== data.head
      ? data.pending_count ?? 0 : 0;
  };
  const notice = () => {
    const data = report();
    return count() && data?.target ? { before: data.head, after: data.target, count: count(), commits: data.changes } : undefined;
  };
  let active: AbortController | undefined;
  let refreshPending = false;
  let checkedLast = false;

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

  /** Only a note under the version, so a failure stays quiet. */
  async function readInstalledLog(controller: AbortController) {
    const head = report()?.head;
    if (!head || !paged()) return;
    const page = await history({ query: '', date: '', head, offset: 0 }, controller).catch(() => undefined);
    const message = page?.commits.find(item => item.hash === head)?.message;
    if (message && !controller.signal.aborted) setLog({ head, message });
  }

  async function load(mode: 'read' | 'check' | 'refresh' | 'reconcile', result?: GitOutcome, expected?: GitResult) {
    const remote = mode === 'check';
    const background = mode === 'refresh';
    if (active || !supported() || (remote && !canCheck())) return;
    const controller = active = new AbortController();
    const previous = change();
    setBusy(true);
    setChecking(remote);
    if (!background) setCancelled(false);
    checkedLast = remote;
    if (!result && !background) setChange(undefined);
    try {
      // Ordinary status reads bypass the writer. A lost write reply needs a barrier.
      const { signal } = controller;
      const data = result === 'unknown' || mode === 'reconcile'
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
        if (result && previous) setChange({
          action: previous.action, outcome: result,
          installed: result === 'applied' ? previous.installed : undefined,
          installRecordFailed: expected?.install_record === 'failed',
          jobReceiptFailed: expected?.job_receipt === 'failed',
          keep: previous.keep || result === 'dirty' || result === 'diverged',
          kept: !!expected?.kept,
        });
        setBusy(false);
        setChecking(false);
        if (refreshPending) refresh();
      }
    }
  }

  /** Stop waiting for a check. It only reads, so nothing has to be undone. */
  function cancelCheck() {
    if (!checking() || !active) return;
    active.abort();
    active = undefined;
    setBusy(false);
    setChecking(false);
    setCancelled(true);
    if (refreshPending) refresh();
  }

  async function listRemotes(signal: AbortSignal) {
    // A visit to the advanced screen can begin while its previous save is still in flight.
    if (savingRemote) await savingRemote.catch(() => undefined);
    signal.throwIfAborted();
    const list = await requestRemotes(signal);
    signal.throwIfAborted();
    setRemotes(list);
    return list;
  }

  async function browseRemote(name: string, expected: string, signal: AbortSignal) {
    // The server reads one remote at a time, behind any check already running.
    const branches = await apiJson('post', branchesPath, { body: { name, expected }, signal, timeoutMs: 45_000 });
    if (!Array.isArray(branches) || !branches.every(item => branch(item) && item.name.startsWith(name + '/')
      && item.name.length > name.length + 1)) throw new HttpError('invalid');
    return branches;
  }

  /** Read the branches of every remote without fetching commits or changing a ref. */
  async function scanRemotes(signal: AbortSignal, recovery = false) {
    setGroups(undefined);
    const { remotes: list, revision } = await listRemotes(signal);
    const first = report()?.upstream?.split('/')[0];
    let rows: RemoteGroup[] = list.map(({ name, url }) => ({ name, url, status: 'loading' as const, branches: [] }))
      .sort((a, b) => Number(b.name === first) - Number(a.name === first));
    if (recovery) rows = [{ name: 'carrot-official', url: 'ajouatom/openpilot', status: 'loading', branches: [] }];
    setGroups(rows);
    for (const { name } of rows) {
      let branches: GitBranch[] | undefined;
      try {
        branches = await browseRemote(name, revision, signal);
      } catch (error) {
        signal.throwIfAborted();
        if (error instanceof HttpError && error.status === 409) {
          setGroups(undefined);
          throw error;
        }
      }
      signal.throwIfAborted();
      rows = rows.map(row => row.name === name
        ? { ...row, status: branches ? 'ready' : 'error', branches: branches ?? [] } : row);
      setGroups(rows);
    }
  }

  async function readWorktree(signal: AbortSignal) {
    try {
      const data = await apiJson('get', worktreePath, { signal, timeoutMs: 20_000 });
      if (![data?.staged, data?.unstaged].every(n => Number.isSafeInteger(n) && n >= 0)) throw new HttpError('invalid');
      if (!signal.aborted) setWorktree(data);
    } catch {
      if (!signal.aborted) setWorktree('error');
    }
  }

  /** Whether this change would replace work that only exists on the device. */
  function replacesWork({ action, name }: Selection) {
    const data = report();
    const files = worktree();
    if (!data || action === 'cleanup') return false;
    if (action === 'recover' || action === 'repair') return true;
    if (typeof files === 'object' && files.staged + files.unstaged > 0) return true;
    if (action === 'install' && data.blocked === 'dirty') return true;
    // Another branch leaves these commits on their own branch.
    return !!(data.local_commits || state() === 'diverged') && (!data.branch || (!!name && name === data.upstream));
  }

  async function saveRemote(body: GitRemoteChange) {
    if (active || !canSaveRemote()) throw new HttpError('cancelled');
    const request = savingRemote = updateRemote(body);
    try {
      return await request;
    } finally {
      if (savingRemote === request) savingRemote = undefined;
    }
  }

  async function updateRemote(body: GitRemoteChange) {
    const controller = active = new AbortController();
    setBusy(true);
    setGroups(undefined);
    setReport(undefined);
    setChange(undefined);
    setFailed(false);
    let reconcile = true;
    try {
      const saved = await requestRemotes(controller.signal, body);
      if (active === controller) setRemotes(saved);
      reconcile = false;
      return saved;
    } catch (error) {
      if (error instanceof HttpError && error.status === 400) reconcile = false;
      throw error;
    } finally {
      if (active === controller) {
        active = undefined;
        await load(reconcile ? 'reconcile' : 'read');
        if (!supported()) setBusy(false);
      }
    }
  }

  function matchesReport(selection: Selection) {
    const data = report();
    if (!canApply() || !data || failed() || selection.head !== data.head || selection.branch !== data.branch) return false;
    if (selection.action === 'install') {
      return pending() && data.checked_at != null && data.target === selection.target && data.upstream === selection.name;
    }
    if (selection.action === 'restore') return true;
    if (selection.action === 'cleanup' || selection.action === 'repair') return selection.target === data.head;
    const matches = (ref: GitBranch) => ref.name === selection.name && ref.hash === selection.target;
    if (selection.action === 'resume') return !!data.local_branches?.some(matches);
    return data.branches.some(matches) || !!groups()?.some(group => group.branches.some(matches));
  }

  async function apply(selection: Selection) {
    if (active || !matchesReport(selection)) return;
    const controller = active = new AbortController();
    const data = report()!;
    setCancelled(false);
    setBusy(true);
    setChange({ action: selection.action, outcome: 'applying', keep: selection.keep,
      installed: selection.action === 'install' ? { before: data.head, after: selection.target,
        count: data.pending_count ?? data.changes.length, commits: data.changes } : undefined });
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
        setGroups(undefined);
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
    setRemotes(undefined);
    setWorktree(undefined);
    setFailed(false);
    setBusy(false);
    setChecking(false);
    setChange(undefined);
    setCancelled(false);
    void load('read');
    document.addEventListener('visibilitychange', refresh);
    return () => {
      document.removeEventListener('visibilitychange', refresh);
      savingRemote = undefined;
      setGroups(undefined);
      refreshPending = false;
      active?.abort();
      active = undefined;
    };
  });

  return { report, busy, checking, cancelled, cancelCheck, state, notice,
    /** The last check failed. The stored state stays on the device. */
    checkFailed: () => failed() && checkedLast, reread: () => load('read'),
    count, pending, canCheck, canApply, change, apply, matchesReport, paged, history, installedLog, readInstalledLog, historySession, refresh,
    canListRemotes, canSaveRemote, remotes, listRemotes, saveRemote, canBrowseRemote, scanRemotes, groups,
    canReadWorktree, readWorktree, worktree, replacesWork, dismiss: () => { if (!active) setChange(undefined); },
    // Both only read. A failed check starts over instead of falling back to the stored state.
    retry: () => load(checkedLast ? 'check' : 'read'), check: () => load('check') };
}

export type UpdateSource = ReturnType<typeof createUpdateSource>;
