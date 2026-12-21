import { For, Show, createEffect, createMemo, createSignal, createUniqueId } from 'solid-js';
import { useNavigate } from '@solidjs/router';
import { Badge, Button, Dialog, IconChevronDown, ProgressBar } from '@carrot/ui';
import { maintenanceAvailable, updateSummary } from '@/entities/maintenance';
import { createNotificationInbox, type AppNotification, type NotificationJob } from '@/entities/notifications';
import { localizedLabel, systemActivity, systemCatalog, systemTaskSummary, type SystemTaskId } from '@/entities/system';
import { locale, t } from '@/shared/i18n';
import './notification-center.css';

type NoticeTarget = SystemTaskId | 'terminal';

function taskFor(action: string): NoticeTarget | undefined {
  if (action.startsWith('git_')) return 'update';
  if (action.startsWith('backup') || action.startsWith('restore')) return 'backup';
  if (action.startsWith('model_')) return 'models';
  if (action === 'shell_cmd' || action === 'remote-support') return 'terminal';
  if (action.startsWith('diagnostic') || action.endsWith('_tmux_log')) return 'diagnostics';
  if (['delete_all_videos', 'delete_all_logs', 'reset_calib', 'reboot', 'rebuild_all'].includes(action)) return 'danger';
  return undefined;
}

function linkTo(task?: NoticeTarget) {
  if (task === 'terminal') {
    const title = t('navTerminal');
    return { href: '/terminal', title, linkLabel: t('noticesOpen', { name: title }) };
  }
  const catalog = systemCatalog();
  const name = catalog && task ? systemTaskSummary(catalog, task, locale())?.name : null;
  return {
    href: task ? '/system/' + task : '/system',
    linkLabel: t('noticesOpen', { name: name ?? t('navSystem') }),
    title: name ?? t('navSystem'),
  };
}

function output(job: NotificationJob) {
  const raw = (job.log || job.result?.out || '').trim();
  if (job.result?.empty_output || /^(?:\(?no (?:output|data)\)?|no sync)$/i.test(raw)) return '';
  return raw;
}

function fromJob(job: NotificationJob, task = taskFor(job.action)): AppNotification {
  const summary = job.result?.update_summary;
  const firstLines = output(job).split('\n').filter(Boolean).slice(0, 2).join('\n');
  let body = job.message || firstLines || t('noticesNoOutput');
  if (job.status === 'failed') body = job.error || job.error_detail || job.message || t('noticesFailure');
  else if (job.status === 'running') body = job.message || t('noticesRunning');
  else if (job.payload?.notice && firstLines) body = firstLines;
  else if (summary) body = t('noticesChanges', { count: summary.commit_count });
  return { id: 'job-' + job.id, job, ...linkTo(task), body };
}

/** Combine public activity sources here so the notification entity has no sibling dependencies. */
export function createNotificationCenter() {
  const inbox = createNotificationInbox((jobs) => {
    const entries = jobs.map((job) => fromJob(job));
    for (const activity of systemActivity()) {
      entries.push(fromJob({
        id: activity.id,
        action: activity.action ?? '',
        created_at: activity.createdAt / 1000,
        message: localizedLabel(activity.message, locale()),
        status: activity.status ?? 'done',
        log: activity.log,
        progress: activity.progress,
        error: activity.error,
      }, activity.taskId));
    }
    if (maintenanceAvailable() || systemCatalog()?.updateAvailable) {
      entries.push({
        ...linkTo('update'),
        id: 'update', title: t('notificationUpdateTitle'), body: t('notificationUpdateBody'),
        job: { id: 'update', action: 'git_pull', status: 'done', created_at: 0,
          result: { update_summary: updateSummary() } },
      });
    }
    entries.push({
      ...linkTo('backup'),
      id: 'backup', title: t('notificationBackupTitle'), body: t('notificationBackupBody'),
      job: { id: 'backup', action: 'backup', status: 'done', created_at: 0, log: t('noticesBackup') },
    });
    return entries;
  });
  const hasUpdate = () => inbox.entries().some((item) => item.id === 'update' && !inbox.read(item));
  return { ...inbox, hasUpdate };
}

type Center = ReturnType<typeof createNotificationCenter>;

function relativeTime(seconds: number, now: number, format: Intl.RelativeTimeFormat) {
  const elapsed = Math.max(0, now / 1000 - seconds);
  if (elapsed >= 86400) return format.format(-Math.floor(elapsed / 86400), 'day');
  if (elapsed >= 3600) return format.format(-Math.floor(elapsed / 3600), 'hour');
  if (elapsed >= 60) return format.format(-Math.floor(elapsed / 60), 'minute');
  return format.format(-Math.floor(elapsed), 'second');
}

function ResultDetails(props: { item: AppNotification; onOpen: () => void }) {
  const job = () => props.item.job;
  const result = () => job().result?.update_summary;
  const details = () => [...new Set([
    job().status === 'failed' && job().message !== props.item.body ? job().message : '',
    job().error_detail !== props.item.body ? job().error_detail : '',
    output(job()),
  ].filter(Boolean))].join('\n');
  return <>
    <Show when={result()}>
      {(change) => (
        <div class="notification-result__changes">
          <strong>{t('noticesChanges', { count: change().commit_count })}</strong>
          <code>{change().before} → {change().after}</code>
          <For each={change().commits}>
            {(commit) => <span><code>{commit.hash}</code> {commit.message}</span>}
          </For>
        </div>
      )}
    </Show>
    <Show when={details()} fallback={
      <Show when={!result() && job().status === 'done' && props.item.body !== t('noticesNoOutput')}>
        <span class="cw-supporting-text">{t('noticesNoOutput')}</span>
      </Show>
    }>
      <pre class="notification-result__log" tabindex="0" role="region" aria-label={t('noticesOutput')}>{details()}</pre>
    </Show>
    <Show when={job().status === 'failed'}>
      <p class="cw-supporting-text">{t('noticesFailedHint')}</p>
    </Show>
    <div class="notification-result__actions">
      <span class="cw-supporting-text">{t('noticesSimulation')}</span>
      <Button size="sm" onClick={props.onOpen}>{props.item.linkLabel}</Button>
    </div>
  </>;
}

export function NotificationCenter(props: { center: Center; open: boolean; onClose: () => void }) {
  const center = props.center;
  const navigate = useNavigate();
  const [expanded, setExpanded] = createSignal('');
  const [confirm, setConfirm] = createSignal(false);
  const [now, setNow] = createSignal(Date.now());
  const timeFormat = createMemo(() => new Intl.RelativeTimeFormat(locale(), { numeric: 'auto' }));
  const percentFormat = createMemo(() => new Intl.NumberFormat(locale(), { style: 'percent' }));
  let body: HTMLDivElement | undefined;
  const focusClose = () => body?.closest('dialog')?.querySelector<HTMLButtonElement>('.cw-dialog__head button')?.focus();
  const showConfirmation = (visible: boolean) => {
    setConfirm(visible);
    queueMicrotask(() => {
      if (!props.open || !body || confirm() !== visible) return;
      const selector = visible ? '.notification-center__cancel' : '.notification-center__clear';
      const target = body.querySelector<HTMLButtonElement>(selector);
      if (target) target.focus();
      else focusClose();
    });
  };
  const canClear = () => center.entries().some((item) => item.job.status !== 'running');
  const records = createMemo(() => new Map(center.entries().map((item) => [item.id, item])));

  createEffect(() => props.open, (open) => {
    setExpanded('');
    setConfirm(false);
    if (!open) return;
    center.refresh();
    setNow(Date.now());
    const timer = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(timer);
  });

  return (
    <Dialog
      open={props.open}
      title={t('appNotificationsTitle')}
      closeLabel={t('close')}
      class="notification-center"
      onClose={props.onClose}
      footer={center.unreadCount() > 0 ? (
        <Button size="sm" onClick={() => { focusClose(); center.markAll(); }}>{t('appNotificationsMarkRead')}</Button>
      ) : undefined}
    >
      <div ref={body} class="notification-center__body">
        <Show when={center.failure() === 'load'}>
          <div class="notification-center__bar">
            <p role="alert">{t('noticesLoadError')}</p>
            <Button size="sm" onClick={() => { focusClose(); center.refresh(); }}>{t('retry')}</Button>
          </div>
        </Show>
        <Show when={center.entries().length} fallback={<p role="status" class="app-sheet-empty">{t('appNotificationsEmpty')}</p>}>
          <Show when={confirm()} fallback={
            <div class="notification-center__bar">
              <span class="cw-supporting-text">{t('noticesHistory', { count: center.entries().length })}</span>
              <Show when={canClear() && center.failure() !== 'load'}>
                <Button size="sm" variant="ghost" class="notification-center__clear" onClick={() => showConfirmation(true)}>{t('noticesClear')}</Button>
              </Show>
            </div>
          }>
            <div class="notification-center__bar">
              <p>{t('noticesConfirm')}</p>
              <Show when={center.failure() === 'clear'}><p role="alert">{t('noticesClearError')}</p></Show>
              <Button size="sm" class="notification-center__cancel" onClick={() => {
                if (center.failure() === 'clear') center.refresh();
                showConfirmation(false);
              }}>{t('cancel')}</Button>
              <Button size="sm" variant="danger" onClick={() => {
                if (!center.clear()) return;
                focusClose();
                setExpanded('');
                setConfirm(false);
              }}>{t('noticesClear')}</Button>
            </div>
          </Show>
          <ul class="app-sheet-list">
            <For each={[...records().keys()]}>
              {(id) => {
                const detailId = createUniqueId();
                const item = () => records().get(id)!;
                const job = () => item().job;
                const status = () => job().status;
                const timestamp = () => job().updated_at ?? job().created_at;
                const active = () => expanded() === id;
                const unread = () => !center.read(item());
                return (
                  <li class="app-notification" data-notice={id} data-status={status()} data-read={unread() ? 'false' : 'true'}>
                    <button
                      type="button"
                      class="notification-center__toggle"
                      data-autofocus={center.entries()[0]?.id === id && center.failure() !== 'load' ? '' : undefined}
                      aria-expanded={active() ? 'true' : 'false'}
                      aria-controls={detailId}
                      onClick={() => {
                        center.markRead(item());
                        setExpanded(active() ? '' : id);
                      }}
                    >
                      <span class="app-notification__copy">
                        <span class="notification-center__heading">
                          <strong class="cw-section-label app-notification__title">{item().title}</strong>
                          <Show when={unread()}>
                            <span class="app-notification__unread" role="img" aria-label={t('appNotificationsUnread')} />
                          </Show>
                        </span>
                        <span class="cw-supporting-text app-notification__body">{item().body}</span>
                        <Show when={timestamp() > 0}>
                          <span class="notification-center__heading">
                            <Badge tone={status() === 'failed' ? 'danger' : status() === 'running' ? 'accent' : 'success'}>
                              {t(status() === 'failed' ? 'noticesFailed' : status() === 'running' ? 'noticesRunning' : 'noticesDone')}
                              <Show when={status() === 'running' && Number.isFinite(job().progress)}>
                                {' '}{percentFormat().format(Math.min(100, Math.max(0, job().progress!)) / 100)}
                              </Show>
                            </Badge>
                            <time class="cw-supporting-text" datetime={new Date(timestamp() * 1000).toISOString()}>
                              {relativeTime(timestamp(), now(), timeFormat())}
                            </time>
                          </span>
                        </Show>
                      </span>
                      <IconChevronDown class="cw-icon--sm" />
                    </button>
                    <Show when={status() === 'running' && Number.isFinite(job().progress)}>
                      <ProgressBar value={job().progress!} ariaLabel={t('noticesProgress')} />
                    </Show>
                    <div id={detailId} class="notification-result" hidden={!active()}>
                      <Show when={active()}>
                        <ResultDetails item={item()} onOpen={() => { props.onClose(); navigate(item().href); }} />
                      </Show>
                    </div>
                  </li>
                );
              }}
            </For>
          </ul>
        </Show>
      </div>
    </Dialog>
  );
}
