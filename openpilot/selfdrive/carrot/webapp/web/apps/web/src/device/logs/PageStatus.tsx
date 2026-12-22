import { onCleanup, onSettled, Show } from 'solid-js';
import { Button, Spinner } from '@carrot/ui';
import type { Labels } from './labels';

function More(props: { label: string; load: () => void }) {
  let anchor: HTMLDivElement | undefined;
  let observer: IntersectionObserver | undefined;
  onSettled(() => {
    if (!anchor) return;
    observer = new IntersectionObserver(entries => {
      if (anchor?.isConnected && entries.some(entry => entry.isIntersecting)) props.load();
    }, { rootMargin: '100px 0px' });
    observer.observe(anchor);
  });
  onCleanup(() => observer?.disconnect());
  return (
    <div class="device-logs__status" ref={anchor}>
      <Button size="sm" onClick={props.load}>{props.label}</Button>
    </div>
  );
}

export function PageStatus(props: { t: Pick<Labels, 'loading' | 'retry'>; kind: 'routes' | 'segments' | 'recordings';
  errorLabel: string; emptyLabel: string; moreLabel: string; loading: boolean; failed: boolean;
  empty: boolean; more: boolean; load: () => void }) {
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
        <div role="status" class="device-logs__status" data-empty={props.kind}>
          {props.emptyLabel}
        </div>
      </Show>
      <Show when={!props.loading && !props.failed && props.more}>
        <More label={props.moreLabel} load={props.load} />
      </Show>
    </>
  );
}
