import { createMemo, createSignal, onCleanup } from 'solid-js';
import { readWebMock } from '@/shared/lib';

/** Offline subset of the Tools job snapshots. Both timestamps are Unix seconds. */
export interface NotificationJob {
  id: string;
  action: string;
  status: 'running' | 'done' | 'failed';
  created_at: number;
  updated_at?: number;
  payload?: { notice?: boolean };
  message?: string;
  progress?: number;
  log?: string;
  error?: string;
  error_detail?: string;
  result?: {
    ok?: boolean;
    out?: string;
    empty_output?: boolean;
    update_summary?: {
      before: string;
      after: string;
      commit_count: number;
      commits: readonly { hash: string; message: string }[];
    };
  };
}

export interface AppNotification {
  id: string;
  title: string;
  body: string;
  href: string;
  linkLabel: string;
  job: NotificationJob;
}

interface NotificationMock {
  notificationJobs?: readonly NotificationJob[];
  failNotifications?: boolean;
  failNotificationClear?: boolean;
}

const mock = (): NotificationMock => readWebMock() as NotificationMock;
const HISTORY_LIMIT = 20;
const ACK_LIMIT = 80;
const STORAGE_KEY = 'cw-web-notifications-v2';
const LEGACY_KEY = 'cw-web-notifications-read-v1';

interface Marks {
  read: string[];
  cleared: string[];
}

function loadMarks(): Marks {
  const ids = (value: unknown) => Array.isArray(value)
    ? value.filter((id): id is string => typeof id === 'string').slice(-ACK_LIMIT) : [];
  try {
    const saved = localStorage.getItem(STORAGE_KEY);
    if (!saved) return { read: localStorage.getItem(LEGACY_KEY) === '1' ? ['backup'] : [], cleared: [] };
    const state = JSON.parse(saved);
    return { read: ids(state?.read), cleared: ids(state?.cleared) };
  } catch {
    return { read: [], cleared: [] };
  }
}

// A running task becoming a result, or a new update revision, deserves a new acknowledgement.
const receipt = ({ id, job }: AppNotification) => id === 'backup' ? id :
  [id, job.created_at, job.status, job.result?.update_summary?.after].join(':');

function snapshot(data: NotificationMock): NotificationJob[] {
  const byId = new Map<string, NotificationJob>();
  if (data.failNotifications) return [];
  for (const job of data.notificationJobs ?? []) {
    if (!job?.id || !Number.isFinite(job.created_at)) continue;
    const prior = byId.get(job.id);
    if (!prior || (prior.updated_at ?? prior.created_at) <= (job.updated_at ?? job.created_at)) byId.set(job.id, job);
  }
  return [...byId.values()];
}

export function createNotificationInbox(getEntries: (jobs: readonly NotificationJob[]) => AppNotification[]) {
  const initial = mock();
  const [marks, setMarks] = createSignal(loadMarks());
  const [jobs, setJobs] = createSignal(snapshot(initial));
  const [failure, setFailure] = createSignal<'load' | 'clear' | null>(initial.failNotifications ? 'load' : null);
  const refresh = () => {
    const data = mock();
    if (data.failNotifications) {
      setFailure('load');
      return;
    }
    setJobs(snapshot(data));
    setFailure(null);
  };

  const sync = (event: StorageEvent) => {
    if (event.key === STORAGE_KEY || event.key === null) setMarks(loadMarks());
  };
  window.addEventListener('storage', sync);
  onCleanup(() => window.removeEventListener('storage', sync));

  const save = (kind: keyof Marks, items: readonly AppNotification[]) => {
    const previous = marks();
    const next = { ...previous, [kind]: [...new Set([...previous[kind], ...items.map(receipt)])].slice(-ACK_LIMIT) };
    setMarks(next);
    // Never persist command output, parameters or device details.
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(next));
      if (next.read.includes('backup')) localStorage.setItem(LEGACY_KEY, '1');
    } catch { /* Keep the in-memory state when storage is unavailable. */ }
  };

  const source = createMemo(() => getEntries(jobs()));
  const entries = createMemo(() => source()
    .filter((item) => !marks().cleared.includes(receipt(item)))
    .sort((a, b) => (b.job.updated_at ?? b.job.created_at) - (a.job.updated_at ?? a.job.created_at))
    .slice(0, HISTORY_LIMIT));
  const read = (item: AppNotification) => marks().read.includes(receipt(item));
  const unreadCount = createMemo(() => entries().filter((item) => !read(item)).length);
  const markRead = (item: AppNotification) => { if (!read(item)) save('read', [item]); };
  const markAll = () => save('read', entries());
  const clear = () => {
    if (mock().failNotificationClear) {
      setFailure('clear');
      return false;
    }
    save('cleared', source().filter((item) => item.job.status !== 'running'));
    setFailure(null);
    return true;
  };
  return { entries, read, unreadCount, markRead, markAll, clear, refresh, failure };
}
