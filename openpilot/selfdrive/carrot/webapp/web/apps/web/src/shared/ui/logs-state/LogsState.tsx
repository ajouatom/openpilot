import { Show } from 'solid-js';
import { Button, IconAlert, Skeleton } from '@carrot/ui';
import { LoadingRegion } from '@/shared/ui/loading';

export function LogsSkeleton(props: { label: string; screen: boolean }) {
  return (
    <LoadingRegion label={props.label}>
      <div class="logs-records logs-skeleton" aria-hidden="true">
        <Show when={props.screen} fallback={
          Array.from({ length: 3 }, () => (
            <div class="logs-card logs-card--dashcam">
              <div class="logs-card__media">
                <Skeleton shape="block" class="logs-preview-wrap" />
                <div class="logs-card__info"><Skeleton /></div>
              </div>
              <div class="logs-card__segments logs-skeleton__segments">
                <Skeleton />
                <div class="logs-segment-list">
                  {Array.from({ length: 3 }, () => <Skeleton shape="text" />)}
                </div>
              </div>
            </div>
          ))
        }>
          {Array.from({ length: 4 }, () => (
            <div class="logs-card logs-card--screen">
              <div class="logs-screen-card__row">
                <Skeleton shape="block" class="logs-screen-card__thumb" />
                <div class="logs-card__meta"><Skeleton shape="text" /></div>
              </div>
            </div>
          ))}
        </Show>
      </div>
    </LoadingRegion>
  );
}

export function LogsErrorView(props: { kind?: string; title: string; hint: string; retryLabel: string; onRetry: () => void }) {
  return (
    <section class="logs-state" role="alert" data-error={props.kind}>
      <span class="logs-state__icon" aria-hidden="true">
        <IconAlert class="cw-icon" />
      </span>
      <h2 class="logs-state__title">{props.title}</h2>
      <p class="logs-state__hint">{props.hint}</p>
      <Button variant="primary" onClick={() => props.onRetry()}>{props.retryLabel}</Button>
    </section>
  );
}
