import { createMemo, createSignal, For, onSettled, Show } from 'solid-js';
import { Badge, Button, Dialog, Spinner, type BadgeTone } from '@carrot/ui';
import type { Job, SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { NotificationRow } from '@/shared/ui/notification';
import { TransferDialog } from '../logs/upload/TransferDialog';
import { uploadLabels } from '../logs/upload/labels';
import { auditHref, labels as menuLabels } from '../menus';
import { copy as settingsCopy } from '../settings/labels';
import { catalogLinks, itemTitle } from '../settings/queries';
import { short } from '../update/describe';
import { labels as updateLabels } from '../update/labels';
import { labels } from './labels';
import type { News } from './news';
import { active, type JobInbox } from './source';
import { relativeTime } from './time';

const targets = {
  git_update: { href: '/system/update', label: 'update' },
  diagnostics: { href: '/system/diagnostics', label: 'diagnostics' },
  assistant_tools: { href: '/system/diagnostics/assistant', label: 'assistant' },
  log_upload: { href: '/logs', label: 'navLogs' },
} as const;
/** The names of a large change would hide the list. */
const namesShown = 12;

const tones: Record<Job['status'], BadgeTone> = {
  queued: 'neutral', running: 'accent', cancel_requested: 'warning', cancel_refused: 'warning',
  succeeded: 'success', partial_failure: 'warning', failed: 'danger', canceled: 'neutral', interrupted: 'warning',
};

function NewsDetail(props: { news: News; locale: Locale; settings: SettingsSnapshot | undefined; visit: (href: string) => void }) {
  const t = () => labels[props.locale];
  const target = () => props.news.kind === 'settings' ? { href: '/settings', label: 'navSettings' as const } : targets.git_update;
  const links = createMemo(() => props.settings ? catalogLinks(props.settings) : new Map<string, string>());
  const Names = (part: { label: string; names: readonly string[] }) => (
    <Show when={part.names.length}>
      <strong>{part.label}</strong>
      <For each={part.names.slice(0, namesShown)}>{name => {
        const item = () => props.settings?.items[name];
        return <span>
          <Show when={item() && links().get(name)} fallback={<code>{name}</code>}>{href =>
            <a href={href()} data-reveal="">{itemTitle(item()!, name, props.locale)}</a>
          }</Show>
        </span>;
      }}</For>
      <Show when={part.names.length > namesShown}><span>{t().more(part.names.length - namesShown)}</span></Show>
    </Show>
  );
  return <>
    <Show when={props.news.kind === 'update' && props.news}>{update =>
      <div class="notification-result__changes">
        <strong>{t().changes(update().count)}</strong>
        <code>{short(update().before)} → {short(update().after)}</code>
        <For each={update().commits}>{commit => <span><code>{short(commit.hash)}</code> {commit.message}</span>}</For>
      </div>
    }</Show>
    <Show when={props.news.kind === 'settings' && props.news}>{change =>
      <div class="notification-result__changes">
        <Names label={t().added} names={change().added} />
        <Names label={t().removed} names={change().removed} />
      </div>
    }</Show>
    <div class="notification-result__actions">
      <Button size="sm" class="notification-result__open" onClick={() => props.visit(target().href)}>
        {t().visit(menuLabels[props.locale][target().label])}
      </Button>
    </div>
  </>;
}

export function JobCenter(props: { inbox: JobInbox; settings: SettingsSnapshot | undefined; locale: Locale; close: () => void; visit: (href: string) => void }) {
  const { inbox } = props;
  const [expanded, setExpanded] = createSignal('');
  const [confirm, setConfirm] = createSignal(false);
  const [upload, setUpload] = createSignal<string>();
  const t = () => labels[props.locale];
  const menu = () => menuLabels[props.locale];
  const time = createMemo(() => new Intl.DateTimeFormat(props.locale, { dateStyle: 'short', timeStyle: 'short' }));
  const percent = createMemo(() => new Intl.NumberFormat(props.locale, { style: 'percent' }));
  const finished = () => inbox.canClear() && inbox.ids().some(id => !active(inbox.entries().get(id)!));
  // News can be put away here. Finished jobs need the device to allow it.
  const clearable = () => !inbox.failed() && (finished() || !!inbox.news().length && (inbox.canClear() || !inbox.ids().length));
  const count = () => inbox.ids().length + inbox.news().length;
  const [now, setNow] = createSignal(Date.now());
  onSettled(() => {
    const timer = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(timer);
  });
  let body: HTMLDivElement | undefined;
  function focus(selector = '.cw-dialog__head button') {
    body?.closest('dialog[open]')?.querySelector<HTMLButtonElement>(selector)?.focus();
  }
  function confirmation(visible: boolean) {
    setConfirm(visible);
    inbox.dismissError();
    queueMicrotask(() => focus(visible ? '.notification-center__cancel' : '.notification-center__clear'));
  }
  async function clear() {
    if (finished() && !await inbox.change()) return;
    inbox.clearNews();
    setConfirm(false);
    if (!inbox.entries().has(expanded())) setExpanded('');
    focus();
  }

  return (
    <Dialog open title={t().title} closeLabel={menu().close} class="notification-center" onClose={props.close}
      footer={inbox.unread() > 0 ? (
        <Button size="sm" class="notification-center__read-all" onClick={() => { focus(); inbox.markAll(); }}>
          {t().markAll}
        </Button>
      ) : undefined}>
      <div ref={body} class="notification-center__body">
        <Show when={inbox.failed()}>
          <div class="notification-center__bar">
            <p role="alert">{t().loadError}</p>
            <Button size="sm" class="notification-center__retry" onClick={() => { focus(); void inbox.refresh(); }}>
              {t().retry}
            </Button>
          </div>
        </Show>
        <Show when={!inbox.loaded() && !inbox.failed()}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
        <Show when={count()} fallback={
          <Show when={inbox.loaded() && !inbox.failed()}><p role="status" class="app-sheet-empty">{t().empty}</p></Show>
        }>
          <div class="notification-center__bar">
            <Show when={confirm() && clearable()} fallback={
              <>
                <span class="cw-supporting-text">{t().history(count())}</span>
                <Show when={clearable()}>
                  <Button size="sm" variant="ghost" class="notification-center__clear"
                    disabled={inbox.busy()} onClick={() => confirmation(true)}>{t().clear}</Button>
                </Show>
                <Show when={inbox.actionError()}>{error => <p role="alert">{t()[error()]}</p>}</Show>
              </>
            }>
              <p>{t().confirm}</p>
              <Show when={inbox.actionError()}>{error => <p role="alert">{t()[error()]}</p>}</Show>
              <Button size="sm" class="notification-center__cancel" disabled={inbox.busy()}
                onClick={() => confirmation(false)}>{t().keep}</Button>
              <Button size="sm" variant="danger" class="notification-center__confirm-clear"
                disabled={inbox.busy()} onClick={clear}>{t().clear}</Button>
            </Show>
          </div>
          <ul class="app-sheet-list">
            <For each={inbox.news()} keyed={item => item.id}>{news => {
              const item = () => news();
              const words = () => {
                const current = item();
                if (current.kind === 'restart') return { title: t().restartTitle, body: t().restartBody };
                if (current.kind === 'update') return { title: t().updateTitle, body: t().updateBody };
                return { title: t().settingsTitle, body: t().settingsBody(current.added.length, current.removed.length) };
              };
              return (
                <NotificationRow id={item().kind} noticeId={item().kind} expanded={expanded() === item().id}
                  autofocus={item().id === inbox.news()[0]?.id && !inbox.failed()} title={words().title} body={words().body}
                  unread={!inbox.newsRead(item())} unreadLabel={t().unread} progressLabel={t().progress}
                  onToggle={() => {
                    inbox.markNews(item());
                    setExpanded(expanded() === item().id ? '' : item().id);
                  }}>
                  <NewsDetail news={item()} locale={props.locale} settings={props.settings} visit={props.visit} />
                </NotificationRow>
              );
            }}</For>
            <For each={inbox.ids()}>{id => {
              const job = () => inbox.entries().get(id)!;
              const notice = () => job().notice;
              const target = () => notice() ? { href: auditHref, label: 'audit' as const } : targets[job().kind];
              const status = () => job().status;
              const stamp = () => new Date(job().updated_at_ms);
              const git = () => job().git;
              // A newer server may report a reason this page cannot name.
              const reason = () => {
                const results: Record<string, string> = updateLabels[props.locale].result;
                const outcome = git()?.outcome;
                return outcome && results[outcome];
              };
              // One step has no measurable progress of its own.
              const progress = () => active(job()) && job().total > 1 ? (job().succeeded + job().failed) / job().total : undefined;
              const summary = () => {
                if (notice()) return settingsCopy[props.locale].jsonCopied.replace('{count}', String(notice()!.count));
                if (job().total > 1) return t().results(job().succeeded, job().failed, job().total);
                if (reason()) return reason();
                return status() === 'succeeded' ? t().done : status() === 'failed' ? t().failure : active(job()) ? t().status[status()] : undefined;
              };
              return (
                <NotificationRow id={id} status={status()} expanded={expanded() === id}
                  autofocus={!inbox.news().length && id === inbox.ids()[0] && !inbox.failed()}
                  title={notice() ? settingsCopy[props.locale].copyJson : t().kind[job().kind]} unread={!inbox.read(job())} unreadLabel={t().unread}
                  onToggle={() => {
                    inbox.mark(job());
                    setExpanded(expanded() === id ? '' : id);
                  }}
                  progress={progress()} progressLabel={t().progress} body={summary()}
                  meta={<>
                    <Badge tone={tones[status()]}>
                      {t().status[status()]}<Show when={progress() !== undefined}>{' '}{percent().format(progress()!)}</Show>
                    </Badge>
                    <time class="cw-supporting-text" datetime={stamp().toISOString()} title={time().format(stamp())}>
                      {relativeTime(job().updated_at_ms, now(), props.locale)}
                    </time>
                  </>}>
                  <Show when={git()}>{detail =>
                    <div class="notification-result__changes">
                      <strong>{t().git[detail().action] ?? t().kind.git_update}</strong>
                      <span><code>{detail().head}</code> → <code>{detail().target}</code></span>
                    </div>
                  }</Show>
                  <Show when={(status() === 'failed' || status() === 'partial_failure') && !reason()}>
                    <p class="cw-supporting-text">{t().failedHint}</p>
                  </Show>
                  <Show when={status() === 'interrupted'}><p class="cw-supporting-text">{t().uncertain}</p></Show>
                  <Show when={status() === 'cancel_requested'}><p role="status">{t().pending}</p></Show>
                  <Show when={status() === 'cancel_refused'}><p role="status">{t().refused}</p></Show>
                  <div class="notification-result__actions">
                    <Show when={job().kind === 'log_upload' && inbox.canReadUpload()} fallback={
                      <Button size="sm" class="notification-result__open" onClick={() => props.visit(target().href)}>
                        {t().visit(menu()[target().label])}
                      </Button>
                    }>
                      <Button size="sm" class="notification-result__upload" onClick={() => setUpload(id)}>
                        {uploadLabels[props.locale].view}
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
      </div>
      <Show keyed when={inbox.canReadUpload() ? upload() : undefined}>{id =>
        <TransferDialog id={id} inbox={inbox} locale={props.locale} close={() => setUpload(undefined)} />
      }</Show>
    </Dialog>
  );
}
