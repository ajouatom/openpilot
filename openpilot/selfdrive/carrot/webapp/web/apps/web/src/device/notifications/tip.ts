import type { JobInbox } from './source';

export type Tip = 'restart' | 'update' | 'updated' | 'sent' | 'sendFailed' | 'added' | 'removed';

/** The most pressing unread news, for the bubble by the bell. */
export function currentTip(inbox: JobInbox): Tip | undefined {
  const news = (kind: string) => inbox.news().find(item => item.kind === kind);
  const unread = (kind: string) => inbox.news().find(item => item.kind === kind && !inbox.newsRead(item));
  if (unread('restart')) return 'restart';
  if (unread('update')) return 'update';
  const jobs = [...inbox.entries().values()].filter(job => !inbox.read(job));
  // Files on the device alone are not a finished update.
  if (!news('restart') && jobs.some(job => job.kind === 'git_update' && job.status === 'succeeded'
    && job.git?.action === 'install' && job.git.outcome === 'applied')) return 'updated';
  const upload = jobs.find(job => job.kind === 'log_upload' && !job.notice);
  if (upload?.status === 'succeeded') return 'sent';
  if (upload?.status === 'failed' || upload?.status === 'partial_failure') return 'sendFailed';
  const settings = unread('settings');
  if (settings?.kind === 'settings') return settings.added.length ? 'added' : 'removed';
}
