import { For, Show } from 'solid-js';
import { Button, IconAlert, Skeleton } from '@carrot/ui';
import { maintenanceIds, supportIds, systemPreferences } from '@/entities/system';
import { t } from '@/shared/i18n';
import { LoadingRegion } from '@/shared/ui/loading';

function TaskPlaceholders(props: { count: number }) {
  return (
    <div class="system-card__list">
      {Array.from({ length: props.count }, () => (
        <div class="system-skeleton__row">
          <Skeleton shape="text" />
          <Skeleton class="system-skeleton__value" />
        </div>
      ))}
    </div>
  );
}

export function SystemLoadingState(props: { overview?: boolean }) {
  return (
    <LoadingRegion label={t('systemLoading')}>
      <div class="system-skeleton" aria-hidden="true">
        <Show when={props.overview} fallback={
          <div class="system-card"><TaskPlaceholders count={maintenanceIds.length + supportIds.length} /></div>
        }>
          <Skeleton shape="block" class="system-skeleton__status" />
          <div class="system-grid">
            <For each={[maintenanceIds, supportIds]}>
              {(ids) => (
                <div class="system-card">
                  <Skeleton class="system-skeleton__title" />
                  <TaskPlaceholders count={ids.length} />
                </div>
              )}
            </For>
            <div class="system-card system-card--setup">
              <Skeleton class="system-skeleton__title" />
              <TaskPlaceholders count={1 + systemPreferences.length} />
            </div>
          </div>
        </Show>
      </div>
    </LoadingRegion>
  );
}

export function SystemErrorState(props: { onRetry: () => void }) {
  return (
    <section class="system-state" role="alert">
      <span class="system-state__icon" aria-hidden="true">
        <IconAlert class="cw-icon" />
      </span>
      <h2 class="system-state__title">{t('systemLoadErrorTitle')}</h2>
      <p class="system-state__hint">{t('systemLoadErrorHint')}</p>
      <Button variant="primary" onClick={() => props.onRetry()}>
        {t('retry')}
      </Button>
    </section>
  );
}
