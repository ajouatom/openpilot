import { Show } from 'solid-js';
import { demoActive } from '@/entities/drive-state';
import {
  Button,
  IconLayout,
  IconNavigation,
  IconRecord,
  IconSound,
  IconSoundOff,
  Spinner,
} from '@carrot/ui';
import { activeDestination, destinationName } from '@/entities/destinations';
import {
  recording,
  recordingPending,
  toggleRecording,
} from '@/entities/screen-recording';
import {
  toggleSound,
  webSettings,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { DriveDock } from './DriveDock';

export interface DriveControlDockProps {
  onOpenLayout: () => void;
  onOpenDestination: () => void;
}

export function DriveControlDock(props: DriveControlDockProps) {
  const settings = () => webSettings();
  const recordLabel = () => t(recording() ? 'driveRecording' : 'driveRecord');
  const destinationTitle = () => {
    const place = activeDestination();
    return place ? `${t('destinationMenu')} · ${destinationName(place)}` : t('destinationMenu');
  };

  return (
    <DriveDock label={t('driveWorkspaceTools')} expandLabel={t('driveDockExpand')} autoCollapse={demoActive()}
      status={<>
          <IconNavigation class={activeDestination()
            ? 'drive-dock-handle__icon drive-dock-handle__icon--active'
            : 'drive-dock-handle__icon'} />
          <Show
            when={settings().soundEnabled}
            fallback={<IconSoundOff class="drive-dock-handle__icon" />}
          >
            <IconSound class="drive-dock-handle__icon drive-dock-handle__icon--active" />
          </Show>
          <Show when={recording()}>
            <IconRecord class="drive-dock-handle__icon drive-dock-handle__icon--record" />
          </Show>
      </>}>
      {runAction => <>
        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn drive-dock__btn--layout"
          aria-label={t('driveLayout')}
          aria-haspopup="dialog"
          onClick={() => runAction(props.onOpenLayout)}
        >
          <IconLayout class="cw-icon cw-icon--sm" />
          <span class="drive-dock__text">{t('driveLayout')}</span>
        </Button>

        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn drive-dock__btn--destination"
          aria-label={t('destinationMenu')}
          title={destinationTitle()}
          aria-haspopup="dialog"
          onClick={() => runAction(props.onOpenDestination)}
        >
          <IconNavigation class={activeDestination() ? 'cw-icon--sm drive-dock__destination-active' : 'cw-icon--sm'} />
          <span class="drive-dock__text">{t('destinationMenu')}</span>
        </Button>

        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn"
          aria-label={t('driveSound')}
          pressed={settings().soundEnabled}
          onClick={() => runAction(toggleSound)}
        >
          <Show
            when={settings().soundEnabled}
            fallback={<IconSoundOff class="cw-icon cw-icon--sm" />}
          >
            <IconSound class="cw-icon cw-icon--sm" />
          </Show>
          <span class="drive-dock__text">{t('driveSound')}</span>
        </Button>

        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn drive-dock__btn--record"
          aria-label={recordLabel()}
          title={recording() ? t('driveRecordStop') : t('driveRecordStart')}
          pressed={recording()}
          disabled={recordingPending()}
          onClick={() => runAction(toggleRecording)}
        >
          <Show when={recordingPending()} fallback={<IconRecord class="cw-icon cw-icon--sm" />}>
            <Spinner size="sm" />
          </Show>
          <span class="drive-dock__text">{recordLabel()}</span>
        </Button>
      </>}
    </DriveDock>
  );
}
