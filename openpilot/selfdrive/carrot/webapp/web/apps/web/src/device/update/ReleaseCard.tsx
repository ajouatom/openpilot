import { createEffect, createUniqueId, For, Show } from 'solid-js';
import { Button, ProgressBar } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ReleaseChanges } from '@/shared/ui/update';
import { short, type Summary } from './describe';
import { labels } from './labels';
import type { UpdateSource } from './source';

export function ReleaseCard(props: {
  source: UpdateSource; summary: Summary; locale: Locale;
  /** Defined while the verified target can be installed as shown. */
  install?: () => void; retryInstall: () => void; goBack?: () => void;
  /** Defined while the installed version waits for a restart. */
  reboot?: () => void;
}) {
  const { report, busy, checking, state, change, canCheck, checkFailed, check, cancelCheck, reread, dismiss } = props.source;
  const t = () => labels[props.locale];
  const id = createUniqueId();
  let actions: HTMLDivElement | undefined;
  let status: HTMLDivElement | undefined;
  const installFailed = () => {
    const last = change();
    // An unknown result needs a fresh reading, never an immediate repeat.
    return last?.action === 'install' && canCheck()
      && !['applying', 'applied', 'unchanged', 'unknown'].includes(last.outcome);
  };
  const failed = () => !props.summary.working() && (checkFailed() || installFailed());
  const changes = () => {
    const last = change();
    if (last?.outcome === 'applied') return last.installed;
    const data = report();
    return data?.target && data.changes.length && state() !== 'error'
      ? { before: data.head, after: data.target, count: data.pending_count ?? data.changes.length, commits: data.changes } : undefined;
  };
  /** The log of the commit in use, once nothing newer is listed above it. */
  const settled = () => !props.summary.working() && !props.source.pending() && !changes();
  createEffect(() => settled() && !busy() && !props.source.installedLog() && report()?.head, head => {
    if (!head) return;
    const controller = new AbortController();
    void props.source.readInstalledLog(controller);
    return () => controller.abort();
  });
  const primary = () => !props.install && !props.goBack && !props.reboot;

  // The pressed button is disabled or replaced while it works.
  createEffect(() => [props.summary.working(), busy(), failed()], () => {
    const frame = requestAnimationFrame(() => {
      if (document.activeElement === document.body && actions?.dataset.pressed) {
        actions.querySelector<HTMLElement>('.device-update__check:enabled, button:last-child:enabled')?.focus({ preventScroll: true });
      }
    });
    return () => cancelAnimationFrame(frame);
  });

  return (
    <section class="system-list maintenance-release" aria-labelledby={id}>
      <div class="system-row maintenance-release__row">
        <div ref={status} class="system-row__copy" role="status" tabindex="-1" data-status="" aria-atomic="true">
          <h2 class="cw-section-title" id={id}>{props.summary.title()}</h2>
          <Show when={props.summary.working()} fallback={
            <For each={props.summary.lines()}>{line => <p class="cw-supporting-text">{line}</p>}</For>
          }>
            <ProgressBar ariaLabel={props.summary.title()} />
          </Show>
        </div>
        <Show when={changes()}>{list =>
          <ReleaseChanges title={t().changes(list().count)} expand={t().expand} collapse={t().collapse}
            note={list().count > list().commits.length ? t().preview(list().commits.length) : undefined}
            result={{ before: short(list().before), after: short(list().after),
              commits: list().commits.map(item => ({ ...item, hash: short(item.hash) })) }} />
        }</Show>
        <Show when={settled() && props.source.installedLog()}>{message =>
          <div class="maintenance-changes"><p class="device-update__message">{message()}</p></div>
        }</Show>
        <div ref={actions} class="system-actions" onClick={() => { actions!.dataset.pressed = 'true'; }}>
          <Show when={checking()}>
            <Button size="sm" class="device-update__stop" onClick={cancelCheck}>{t().stop}</Button>
          </Show>
          <Show when={failed()}>
            <Button variant="ghost" size="sm" class="device-update__dismiss" disabled={busy()}
              onClick={() => { if (checkFailed()) void reread(); else dismiss(); }}>{t().cancel}</Button>
            <Button variant="primary" size="sm" class="device-update__retry" disabled={busy()}
              onClick={() => { if (checkFailed()) void check(); else props.retryInstall(); }}>{t().retry}</Button>
          </Show>
          <Show when={!checking() && !failed()}>
            <Button variant={primary() ? 'primary' : 'ghost'} size="sm" class="device-update__check"
              disabled={busy() || !canCheck()} onClick={() => void check()}>
              {report()?.checked_at != null ? t().recheck : t().check}
            </Button>
            <Show when={props.install}>
              <Button variant="primary" size="sm" class="device-update__install" disabled={busy()}
                aria-haspopup="dialog" onClick={() => props.install?.()}>{t().install}</Button>
            </Show>
            <Show when={props.goBack}>
              <Button variant={props.reboot ? 'secondary' : 'primary'} size="sm" class="device-update__back" disabled={busy()}
                aria-haspopup="dialog" onClick={() => props.goBack?.()}>{t().back}</Button>
            </Show>
            <Show when={props.reboot}>
              <Button variant={props.install ? 'secondary' : 'primary'} size="sm" class="device-update__reboot" disabled={busy()}
                aria-haspopup="dialog" onClick={() => props.reboot?.()}>{t().rebootNow}</Button>
            </Show>
          </Show>
        </div>
      </div>
    </section>
  );
}
