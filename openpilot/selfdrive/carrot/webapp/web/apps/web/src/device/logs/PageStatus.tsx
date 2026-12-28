import { onCleanup, onSettled, Show } from 'solid-js';
import { Button, Spinner } from '@carrot/ui';
import { LogsErrorView, LogsSkeleton } from '@/shared/ui/logs-state';
import type { Labels } from './labels';

function More(props: { label: string; load: () => void }) {
  let anchor: HTMLDivElement | undefined;
  let observer: IntersectionObserver | undefined;
  onSettled(() => {
    if (!anchor) return;
    observer = new IntersectionObserver(entries => {
      if (anchor?.isConnected && entries.some(entry => entry.isIntersecting)) props.load();
    }, { rootMargin: '160px 0px' });
    observer.observe(anchor);
  });
  onCleanup(() => observer?.disconnect());
  return (
    <div class="logs-load-more device-logs__status" ref={anchor}>
      <Button size="sm" variant="ghost" onClick={props.load}>{props.label}</Button>
    </div>
  );
}

type Status = {
  kind: 'routes' | 'segments' | 'recordings'; loading: boolean; failed: boolean;
  empty: boolean; more: boolean; load: () => void;
};

export function PageStatus(props: Status & {
  t: Pick<Labels, 'loading' | 'retry'>; errorLabel: string; emptyLabel: string; moreLabel: string;
}) {
  return (
    <>
      <Show when={props.loading}>
        <div class="device-logs__status" role="status"><Spinner />{props.t.loading}</div>
      </Show>
      <Show when={!props.loading && props.failed}>
        <div class="device-logs__status" data-error={props.kind}>
          <span role="alert">{props.errorLabel}</span>
          <Button size="sm" onClick={props.load}>{props.t.retry}</Button>
        </div>
      </Show>
      <Show when={!props.loading && !props.failed && props.empty}>
        <p role="status" class="logs-empty" data-empty={props.kind}>{props.emptyLabel}</p>
      </Show>
      <Show when={!props.loading && !props.failed && props.more}>
        <More label={props.moreLabel} load={props.load} />
      </Show>
    </>
  );
}

/** The whole list has its own first load and failure. Later pages report below the cards. */
export function RecordStatus(props: Omit<Status, 'empty' | 'more'> & { t: Labels; shown: number; total: number }) {
  return (
    <Show when={!props.shown && (props.loading || props.failed)} fallback={
      <PageStatus {...props} empty={!props.total} more={props.shown < props.total} errorLabel={props.t.routeError}
        emptyLabel={props.t.noRoutes} moreLabel={props.t.moreRecords(props.total - props.shown)} />
    }>
      <Show when={props.failed} fallback={
        <LogsSkeleton label={props.t.loadingRecords} screen={props.kind === 'recordings'} />
      }>
        <LogsErrorView kind={props.kind} title={props.t.routeError} hint={props.t.errorHint}
          retryLabel={props.t.retry} onRetry={props.load} />
      </Show>
    </Show>
  );
}
