import { Show, createEffect, createSignal, onSettled } from 'solid-js';
import { Button, IconAlert, IconCamera, IconReset } from '@carrot/ui';
import type { DriveSnapshot } from '@/entities/drive-state';
import { demoActive, demoPaused, demoSeconds, demoVideoFailed, setDemoVideoFailed, startVision, visionPhase } from '@/entities/drive-state';
import { sampleRoadPoster, sampleRoadVideo } from '@/entities/logs';
import { bluetoothStatus } from '@/entities/bluetooth';
import { DriveScene } from './DriveScene';
import type { DisplayMode } from '@/entities/web-settings';
import { t } from '@/shared/i18n';
// @ts-expect-error legacy plain-JS HUD overlay copied verbatim from openpilot
import { createHudOverlay } from './legacy/hud/index.js';
import clusterFont from '@artwork/fonts/KaiGenGothicKR-Bold.ttf?url';
import { buildLegacyHudPayload, demoObdPayload, type LegacyHudOverlay } from './drive-vision';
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
  const hudActive = () => phase() === 'live' && props.hudVisible && Boolean(props.snapshot.telemetry);
  let stageRef: HTMLElement | undefined;
  const [overlay, setOverlay] = createSignal<(LegacyHudOverlay & { root: HTMLElement }) | null>(null);

  const stateLabel = () => {
    if (phase() === 'connecting') return t('driveVisionStateConnecting');
    if (phase() === 'unavailable') return t(demoActive() ? 'liveDisconnected' : 'driveVisionStateUnavailable');
    return t('driveDisconnected');
  };

  const handlePrimaryAction = () => {
    startVision();
  };

  onSettled(() => {
    let hud: LegacyHudOverlay | null = null;

    if (stageRef) {
      const renderer = createHudOverlay(document, clusterFont) as LegacyHudOverlay & { root: HTMLElement };
      renderer.root.setAttribute('role', 'img');
      stageRef.appendChild(renderer.root);
      hud = renderer;
      hud.startLayout?.(globalThis);
      setOverlay(renderer);
    }

    return () => {
      hud?.destroy?.();
    };
  });

  createEffect(
    () => ({
      mounted: overlay(),
      phase: phase(),
      visible: props.hudVisible,
      telemetry: props.snapshot.telemetry,
      obd: bluetoothStatus().enabled && !!bluetoothStatus().obdDevice,
      label: t('driveHudLabel'),
    }),
    (state) => {
      if (!state.mounted) return;
      if (state.phase === 'live' && state.visible && state.telemetry) {
        state.mounted.activate();
        state.mounted.update(buildLegacyHudPayload(state.telemetry, demoObdPayload(state.telemetry, state.obd)));
        state.mounted.root.setAttribute('aria-label', state.label + ' · ' + state.telemetry.speedKph + ' ' + t('driveSpeedUnit'));
      } else {
        state.mounted.deactivate();
      }
    },
  );

  return (
    <section
      ref={stageRef}
      class="drive-stage"
      data-phase={phase()}
      data-hud-active={hudActive() ? 'true' : 'false'}
      data-display-mode={props.displayMode}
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

      <Show when={phase() === 'live' && props.snapshot.telemetry}>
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
          </>
        )}
      </Show>

      <Show when={phase() === 'live' ? (props.snapshot.telemetry?.alert ?? null) : null}>
        {(alert) => (
          <div class="drive-hud__alert drive-vision-alert" data-tone={alert().tone} role="status">
            <IconAlert class="cw-icon cw-icon--sm" />
            <span>{alert().code === 'gap' ? t('driveAlertGap') : t('driveAlertSpeed')}</span>
          </div>
        )}
      </Show>
    </section>
  );
}
