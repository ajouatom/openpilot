import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import { Badge, Button, Dialog, IconChevronRight, Spinner, type BadgeTone } from '@carrot/ui';
import type { Job } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { NotificationRow } from '@/shared/ui/notification';
import { UploadStatus } from '../logs/upload/UploadStatus';
import { uploadLabels } from '../logs/upload/labels';
import { auditHref, labels as menuLabels } from '../menus';
import { copy as settingsCopy } from '../settings/labels';
import { labels } from './labels';
import { active, type JobInbox } from './source';

const targets = {
  git_update: { href: '/system/update', label: 'update' },
  diagnostics: { href: '/system/diagnostics', label: 'diagnostics' },
  assistant_tools: { href: '/system/diagnostics/assistant', label: 'assistant' },
  log_upload: { href: '/logs', label: 'navLogs' },
} as const;

const tones: Record<Job['status'], BadgeTone> = {
  queued: 'neutral', running: 'accent', cancel_requested: 'warning', cancel_refused: 'warning',
  succeeded: 'success', partial_failure: 'warning', failed: 'danger', canceled: 'neutral', interrupted: 'warning',
};

export function JobCenter(props: {
  inbox: JobInbox; locale: Locale; restore: string | null; pendingLabel?: string;
  close: () => void; visit: (href: string, id: string | null) => void;
}) {
  const { inbox } = props;
  const [expanded, setExpanded] = createSignal(props.restore ?? '');
  const [confirm, setConfirm] = createSignal(false);
  const [upload, setUpload] = createSignal<string>();
  const t = () => labels[props.locale];
  const menu = () => menuLabels[props.locale];
  const time = createMemo(() => new Intl.DateTimeFormat(props.locale, { dateStyle: 'short', timeStyle: 'short' }));
  const missing = () => !!expanded() && inbox.loaded() && !inbox.failed() && !inbox.entries().has(expanded());
  const clearable = () => inbox.canClear() && inbox.ids().some(id => !active(inbox.entries().get(id)!));
  let body: HTMLDivElement | undefined;
  function focus(selector?: string) {
    const dialog = body?.closest('dialog[open]');
    const control = selector && dialog?.querySelector<HTMLButtonElement>(selector);
    if (control) control.focus();
    else dialog?.querySelector<HTMLButtonElement>('.cw-dialog__head button')?.focus();
  }
  function confirmation(visible: boolean) {
    setConfirm(visible);
    inbox.dismissError();
    queueMicrotask(() => focus(visible ? '.notification-center__cancel' : '.notification-center__clear'));
  }
  createEffect(() => missing(), lost => {
    if (lost) queueMicrotask(() => focus());
  });
  // The native dialog sets initial focus before an asynchronous history may arrive.
  let restore = props.restore;
  createEffect(() => inbox.loaded(), loaded => {
    if (restore === '' || (!loaded && restore !== null)) return;
    const selector = restore === null ? '.notification-center__update'
      : '[data-job-id="' + CSS.escape(restore) + '"] .notification-center__toggle';
    restore = '';
    requestAnimationFrame(() => focus(selector));
  });

  return (
    <Dialog open title={t().title} closeLabel={menu().close} class="notification-center" onClose={props.close}
      footer={inbox.unread() > 0 ? (
        <Button size="sm" class="notification-center__read-all" onClick={() => { focus(); inbox.markAll(); }}>
          {t().markAll}
        </Button>
      ) : undefined}>
      <div ref={body} class="notification-center__body">
        <Show when={props.pendingLabel}>{pending =>
          <button type="button" class="app-sheet-option notification-center__update"
            onClick={() => props.visit(targets.git_update.href, null)}>
            <span class="app-sheet-option__copy">
              <span class="app-sheet-option__title">{menu().update}</span>
              <span class="cw-supporting-text">{pending()}</span>
            </span>
            <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
          </button>
        }</Show>
        <Show when={inbox.failed()}>
          <div class="notification-center__bar">
            <p role="alert">{t().loadError}</p>
            <Button size="sm" class="notification-center__retry" onClick={() => { focus(); void inbox.refresh(); }}>
              {t().retry}
            </Button>
          </div>
        </Show>
        <Show when={inbox.actionError()}>{error => <p role="alert">{t()[error()]}</p>}</Show>
        <Show when={missing()}><p role="status">{t().missing}</p></Show>
        <Show when={inbox.loaded()} fallback={
          <Show when={!inbox.failed()}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
        }>
          <Show when={inbox.ids().length} fallback={
            <Show when={!props.pendingLabel && !missing() && !inbox.failed()}><p role="status" class="app-sheet-empty">{t().empty}</p></Show>
          }>
            <div class="notification-center__bar">
              <Show when={confirm() && clearable()} fallback={
                <>
                  <span class="cw-supporting-text">{t().history(inbox.ids().length)}</span>
                  <Show when={clearable()}>
                    <Button size="sm" variant="ghost" class="notification-center__clear"
                      disabled={inbox.busy() || inbox.failed()} onClick={() => confirmation(true)}>{t().clear}</Button>
                  </Show>
                </>
              }>
                <p>{t().confirm}</p>
                <Button size="sm" class="notification-center__cancel" disabled={inbox.busy()}
                  onClick={() => confirmation(false)}>{t().keep}</Button>
                <Button size="sm" variant="danger" class="notification-center__confirm-clear"
                  disabled={inbox.busy() || inbox.failed()} onClick={async () => {
                    if (await inbox.change()) {
                      setConfirm(false);
                      if (!inbox.entries().has(expanded())) setExpanded('');
                      focus();
                    }
                  }}>{t().clear}</Button>
              </Show>
            </div>
            <ul class="app-sheet-list">
              <For each={inbox.ids()}>{id => {
                const job = () => inbox.entries().get(id)!;
                const notice = () => job().notice;
                const target = () => notice() ? { href: auditHref, label: 'audit' as const } : targets[job().kind];
                const status = () => job().status;
                const stamp = () => new Date(job().updated_at_ms);
                const progress = () => active(job()) ? (job().succeeded + job().failed) / job().total : undefined;
                return (
                  <NotificationRow id={id} status={status()} expanded={expanded() === id}
                    autofocus={id === (props.restore || inbox.ids()[0]) && !inbox.failed()}
                    title={notice() ? settingsCopy[props.locale].copyJson : t().kind[job().kind]} unread={!inbox.read(job())} unreadLabel={t().unread}
                    onToggle={() => {
                      inbox.mark(job());
                      setExpanded(expanded() === id ? '' : id);
                    }}
                    progress={progress()} progressLabel={t().progress}
                    body={notice() ? settingsCopy[props.locale].jsonCopied.replace('{count}', String(notice()!.count))
                      : job().total > 1 ? t().results(job().succeeded, job().failed, job().total) : undefined}
                    meta={<>
                      <Badge tone={tones[status()]}>{t().status[status()]}</Badge>
                      <time class="cw-supporting-text" datetime={stamp().toISOString()}>{time().format(stamp())}</time>
                    </>}>
                    <span class="cw-supporting-text">{t().jobId} · <code>{id}</code></span>
                    <Show when={status() === 'interrupted'}><p>{t().uncertain}</p></Show>
                    <Show when={status() === 'cancel_requested'}><p role="status">{t().pending}</p></Show>
                    <Show when={status() === 'cancel_refused'}><p role="status">{t().refused}</p></Show>
                    <div class="notification-result__actions">
                      <Button size="sm" class="notification-result__open" onClick={() => props.visit(target().href, id)}>
                        {t().visit(menu()[target().label])}
                      </Button>
                      <Show when={job().kind === 'log_upload' && inbox.canReadUpload()}>
                        <Button size="sm" class="notification-result__upload" onClick={() => setUpload(id)}>
                          {uploadLabels[props.locale].details}
                        </Button>
                      </Show>
                      <Show when={inbox.canCancel() && job().cancelable}>
                        <Button size="sm" variant="ghost" class="notification-result__cancel"
                          disabled={inbox.busy() || inbox.failed()} onClick={() => {
                            focus('[data-job-id="' + CSS.escape(id) + '"] .notification-center__toggle');
                            void inbox.change(job());
                          }}>{t().cancel}</Button>
                      </Show>
                    </div>
                  </NotificationRow>
                );
              }}</For>
            </ul>
          </Show>
        </Show>
      </div>
      <Show keyed when={inbox.canReadUpload() ? upload() : undefined}>{id =>
        <Dialog open title={uploadLabels[props.locale].details} closeLabel={menu().close} class="log-upload-details"
          onClose={() => setUpload(undefined)}>
          <UploadStatus id={id} locale={props.locale} canCancel={inbox.canCancel()} canRetry={inbox.canRetryUpload()} />
        </Dialog>
      }</Show>
    </Dialog>
  );
}
