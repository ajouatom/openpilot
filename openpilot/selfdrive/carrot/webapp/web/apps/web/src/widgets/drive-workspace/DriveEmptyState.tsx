import { Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, IconPlay, Spinner } from '@carrot/ui';
import { demoActive, startDemo } from '@/entities/drive-state';
import { t } from '@/shared/i18n';

export function DriveDemoStart() {
  return (
    <Button size="sm" class="live-drive-start" aria-label={t('liveStart')} title={t('liveStart')} onClick={startDemo}>
      <IconPlay class="cw-icon cw-icon--sm" />
      <span>{t('liveDemo')}</span>
    </Button>
  );
}

export type DriveEmptyTone = 'idle' | 'connecting' | 'unavailable';

export interface DriveEmptyStateProps {
  variant: 'stage' | 'pane';
  name: string;
  state: string;
  hint?: string;
  tone?: DriveEmptyTone;
  action?: JSX.Element;
}

/**
 * Drive 영역 공통 빈 상태/상태 줄.
 * Vision 로비, 연결되지 않은 Navi·Insights가 같은 위치·타이포·색 토큰을 공유한다.
 */
export function DriveEmptyState(props: DriveEmptyStateProps) {
  const tone = () => props.tone ?? 'idle';
  const isAlert = () => tone() === 'unavailable';

  return (
    <div
      class={`drive-empty-state drive-empty-state--${props.variant}`}
      data-state={tone()}
      role={isAlert() ? 'alert' : 'status'}
      aria-live={isAlert() ? undefined : 'polite'}
    >
      <div class="drive-empty-state__row">
        <Show
          when={tone() === 'connecting'}
          fallback={<span class="drive-empty-state__dot" aria-hidden="true" />}
        >
          <Spinner size="sm" />
        </Show>
        <span class="drive-empty-state__name">{props.name}</span>
        <span class="drive-empty-state__state">{props.state}</span>
        <Show when={props.action}>
          <span class="drive-empty-state__action">{props.action}</span>
        </Show>
        <Show when={props.variant === 'stage' && !demoActive() && tone() !== 'connecting'}>
          <DriveDemoStart />
        </Show>
      </div>
      <Show when={props.hint}>
        <p class="drive-empty-state__hint">{props.hint}</p>
      </Show>
    </div>
  );
}
