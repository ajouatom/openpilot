import { Show } from 'solid-js';
import { DriveBlank, type DriveEmptyStateProps } from './DriveBlank';
export type { DriveEmptyStateProps, DriveEmptyTone } from './DriveBlank';
import { Button, IconPlay } from '@carrot/ui';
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

export function DriveEmptyState(props: DriveEmptyStateProps) {
  return (
    <DriveBlank {...props}>
      <Show when={props.variant === 'stage' && !demoActive() && props.tone !== 'connecting'}>
        <DriveDemoStart />
      </Show>
    </DriveBlank>
  );
}
