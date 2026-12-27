import { Show, createEffect, createSignal, onSettled } from 'solid-js';
import { Button, IconCamera, IconReset } from '@carrot/ui';
import type { DriveSnapshot } from '@/entities/drive-state';
import { demoActive, demoPaused, demoSeconds, demoVideoFailed, setDemoVideoFailed, startVision, visionPhase } from '@/entities/drive-state';
import { sampleRoadPoster, sampleRoadVideo } from '@/entities/logs';
import type { DisplayMode } from '@/entities/web-settings';
import { DriveScene } from './DriveScene';
import { t } from '@/shared/i18n';
import { DriveHud } from './DriveHud';
import { DriveEmptyState } from './DriveEmptyState';

export interface DriveStageProps {
  snapshot: DriveSnapshot;
  displayMode: DisplayMode;
  hudVisible: boolean;
}

function RoadVideo() {
  let video!: HTMLVideoElement;
  const [hidden, setHidden] = createSignal(document.hidden);
  onSettled(() => {
    const align = () => {
      if (Number.isFinite(video.duration) && video.duration > 0) video.currentTime = demoSeconds() % video.duration;
    };
    video.addEventListener('loadedmetadata', align);
    const visibility = () => setHidden(document.hidden);
    document.addEventListener('visibilitychange', visibility);
    align();
    return () => {
      video.removeEventListener('loadedmetadata', align);
      document.removeEventListener('visibilitychange', visibility);
      video.pause();
    };
  });

  createEffect(() => demoPaused() || hidden(), (paused) => {
    if (paused) video.pause();
    else void video.play().catch((error) => {
      if (video.isConnected && error.name !== 'AbortError') setDemoVideoFailed(true);
    });
  });

  return (
    <video ref={video} class="live-drive-video" src={sampleRoadVideo} poster={sampleRoadPoster}
      aria-label={t('liveRoad')} muted playsinline loop onError={() => setDemoVideoFailed(true)} />
  );
}

export function DriveStage(props: DriveStageProps) {
  const phase = () => visionPhase();
  const telemetry = () => phase() === 'live' ? props.snapshot.telemetry : null;

  const stateLabel = () => {
    if (phase() === 'connecting') return t('driveVisionStateConnecting');
    if (phase() === 'unavailable') return t(demoActive() ? 'liveDisconnected' : 'driveVisionStateUnavailable');
    return t('driveDisconnected');
  };

  const handlePrimaryAction = () => {
    startVision();
  };

  return (
    <section
      class="drive-stage"
      data-display-mode={props.displayMode}
      data-phase={phase()}
      aria-label={t('driveVisionTitle')}
    >
      <Show when={phase() !== 'live'}>
        <DriveEmptyState
          variant="stage"
          name={t('driveVisionName')}
          tone={phase() === 'idle' ? 'idle' : phase() === 'connecting' ? 'connecting' : 'unavailable'}
          state={stateLabel()}
          hint={
            phase() === 'connecting'
              ? undefined
              : phase() === 'unavailable'
                ? demoActive() ? undefined : t('driveVisionUnavailableHint')
                : t('driveVisionNoData')
          }
          action={
            phase() === 'connecting' ? undefined : (
              <Button
                variant="primary"
                size="sm"
                class="drive-empty-state__btn"
                aria-label={phase() === 'unavailable' ? t('retry') : t('driveVisionStart')}
                onClick={handlePrimaryAction}
              >
                <Show
                  when={phase() === 'unavailable'}
                  fallback={<IconCamera class="cw-icon cw-icon--sm" />}
                >
                  <IconReset class="cw-icon cw-icon--sm" />
                </Show>
                <span>{phase() === 'unavailable' ? t('retry') : t('driveVisionStart')}</span>
              </Button>
            )
          }
        />
      </Show>

      <Show when={telemetry()}>
        {(telemetry) => (
          <>
            <Show when={!demoVideoFailed()} fallback={
              <>
                <DriveScene telemetry={telemetry()} displayMode={props.displayMode} />
                <span class="live-drive-fallback">{t('liveNoVideo')}</span>
              </>
            }>
              <RoadVideo />
            </Show>
            <Show when={props.hudVisible}><DriveHud telemetry={telemetry()} /></Show>
          </>
        )}
      </Show>
    </section>
  );
}
