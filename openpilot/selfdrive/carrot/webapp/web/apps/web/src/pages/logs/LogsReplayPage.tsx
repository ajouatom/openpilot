import { Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { useLocation, useNavigate, useParams } from '@solidjs/router';
import {
  Button,
  IconAlert,
  IconChevronLeft,
  MediaControls,
  IconSkipNext,
  IconSkipPrevious,
  IconButton,
  Spinner,
  Switch as ToggleSwitch,
} from '@carrot/ui';
import { DriveScene, ReplayHud } from '@/widgets/drive-workspace';
import {
  clampReplayTime,
  formatReplayTime,
  loadReplaySegment,
  recordedSegment,
  reloadReplaySegment,
  replaySegment,
  replayStatus,
  replayTelemetryAt,
} from '@/entities/drive-replay';
import {
  setReplayHudVisible,
  webSettings,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import type { ReplaySeek } from './ui/ReplayInsightsPanel';
import { LoadingDelay } from '@/shared/ui/loading';
import { PlaybackRateButton, createPlaybackRate, replayClock } from './ui/ReplayPlayback';
import { ReplayAnalysis } from './ui/ReplayAnalysis';
import { replayPath } from './replayPath';
import './replay.css';

function ReplayState(props: {
  tone: 'loading' | 'error' | 'not_found';
  backLabel: string;
  onBack: () => void;
  onRetry: () => void;
}) {
  const title = () => {
    if (props.tone === 'not_found') return t('driveReplayNotFound');
    if (props.tone === 'error') return t('driveReplayLoadError');
    return '';
  };
  return (
    <div class="replay-state">
      <div
        class="replay-state__panel"
        role={props.tone === 'loading' ? 'status' : 'alert'}
        aria-live={props.tone === 'loading' ? 'polite' : undefined}
      >
        <Show
          when={props.tone !== 'loading'}
          fallback={
            <LoadingDelay>
              <Spinner size="lg" />
              <p class="replay-state__text">{t('driveReplayLoading')}</p>
            </LoadingDelay>
          }
        >
          <span class="replay-state__icon" aria-hidden="true">
            <IconAlert class="cw-icon" />
          </span>
          <h2 class="replay-state__title">{title()}</h2>
          <Show when={props.tone === 'error'}>
            <Button variant="primary" size="sm" onClick={() => props.onRetry()}>
              {t('retry')}
            </Button>
          </Show>
        </Show>
        <Button variant="secondary" size="sm" onClick={() => props.onBack()}>
          <IconChevronLeft class="cw-icon cw-icon--sm" />
          {props.backLabel}
        </Button>
      </div>
    </div>
  );
}

/** Replace bookmarked Drive URLs so Back never bounces through a redirect. */
export function LegacyReplayLink() {
  const navigate = useNavigate();
  const params = useParams();
  onSettled(() => {
    const segment = String(params.segment ?? '');
    const state = window.history.state;
    navigate(replayPath(segment, !state?.fromLogs), {
      replace: true,
      state: state?.fromLogs ? { listPath: '/logs', playSegment: state.playSegment } : undefined,
    });
  });
  return null;
}

export function LogsReplayPage() {
  const params = useParams();
  const navigate = useNavigate();
  const location = useLocation<{ listPath?: string; playSegment?: string }>();
  const entry = () => location.state ?? window.history.state;
  const fromList = () => entry()?.listPath === '/logs';
  const demo = () => location.query.demo === '1';
  const activeSegment = createMemo(() => {
    const segment = replaySegment();
    return segment && !demo() ? recordedSegment(segment) : segment;
  });
  const backLabel = () => t('driveReplayBackLogs');
  const goBack = () => {
    if (fromList()) navigate(-1);
    else navigate('/logs', { replace: true });
  };

  const [playing, setPlaying] = createSignal(false);
  const [timeSec, setTimeSec] = createSignal(0);
  const telemetry = createMemo(() => {
    const segment = activeSegment();
    return segment && replayTelemetryAt(segment, timeSec());
  });
  const rate = createPlaybackRate();
  const [seeking, setSeeking] = createSignal(false);
  let seekControl: HTMLInputElement | undefined;

  let playTimer: number | undefined;

  const segmentId = () => {
    const value = (params as Record<string, unknown>).segment;
    return typeof value === 'string' ? value : '';
  };
  const settings = () => webSettings();

  const stopTimer = () => {
    if (playTimer !== undefined) {
      window.clearInterval(playTimer);
      playTimer = undefined;
    }
  };

  createEffect(
    () => segmentId(),
    (id) => {
      setSeeking(false);
      setPlaying(false);
      setTimeSec(0);
      void loadReplaySegment(id);
    },
  );

  createEffect(
    () => replaySegment()?.id,
    (id) => {
      setPlaying(Boolean(id && id === segmentId() && fromList() && entry()?.playSegment === id));
      setTimeSec(0);
    },
  );

  createEffect(
    () => ({ playing: playing() && !seeking(), status: replayStatus(), id: replaySegment()?.id }),
    (state) => {
      stopTimer();
      if (!state.playing || state.status !== 'ready') return;
      playTimer = window.setInterval(() => {
        const segment = activeSegment();
        if (!segment) {
          setPlaying(false);
          return;
        }
        setTimeSec((previous) => {
          const next = clampReplayTime(previous + rate.value(), segment.durationSec);
          if (next >= segment.durationSec) setPlaying(false);
          return next;
        });
      }, 1000);
    },
  );

  const seekTo = (seconds: number) => {
    const segment = activeSegment();
    if (!segment) return;
    const position = clampReplayTime(seconds, segment.durationSec);
    setTimeSec(position);
    if (position >= segment.durationSec && !seeking()) setPlaying(false);
  };

  const seekEvent: ReplaySeek = (seconds, source) => {
    seekTo(seconds);
    // Keep the graph under the pointer or keyboard focus while scrubbing.
    if (source !== 'jump') return;
    seekControl?.scrollIntoView({ block: 'nearest', inline: 'nearest' });
  };

  onSettled(() => () => stopTimer());

  const changeSeeking = (active: boolean) => {
    setSeeking(active);
    if (!active && timeSec() >= (activeSegment()?.durationSec ?? 0)) setPlaying(false);
  };

  const togglePlay = () => {
    const segment = activeSegment();
    if (!segment) return;
    if (!playing() && timeSec() >= segment.durationSec) setTimeSec(0);
    setPlaying(!playing());
  };

  const goSegment = (id: string | null) => {
    if (!id) return;
    setPlaying(false);
    setTimeSec(0);
    // Keep the original list one step away while browsing adjacent segments.
    navigate(replayPath(id, demo()), {
      replace: true,
      state: fromList() ? { listPath: '/logs' } : undefined,
    });
  };

  return (
    <div class="replay-page">
      <h1 class="replay-page__heading">{t('driveReplayHeading')}</h1>
      <Show
        when={replayStatus() === 'ready' ? activeSegment() : null}
        fallback={
          <ReplayState
            tone={
              replayStatus() === 'not_found'
                ? 'not_found'
                : replayStatus() === 'error'
                  ? 'error'
                  : 'loading'
            }
            backLabel={backLabel()}
            onBack={goBack}
            onRetry={() => void reloadReplaySegment(segmentId())}
          />
        }
      >
        {(segment) => (
          <div class="replay-workspace">
            <section class="replay-stage" aria-label={t('driveReplayStageLabel')}>
              <DriveScene telemetry={telemetry() ?? segment().telemetry} displayMode={settings().displayMode} />

              <Show when={settings().replayHudVisible}>
                <ReplayHud telemetry={telemetry() ?? segment().telemetry}
                  clock={replayClock(segment().startEpoch, timeSec())} />
              </Show>

              <div class="replay-top">
                <Button
                  variant="secondary"
                  size="sm"
                  class="replay-back"
                  aria-label={backLabel()}
                  onClick={goBack}
                >
                  <IconChevronLeft class="cw-icon cw-icon--sm" />
                  <span class="replay-back__text">{backLabel()}</span>
                </Button>
                <div class="replay-chip">
                  <span class="replay-chip__segment">
                    {t('driveReplaySegment', { index: segment().index, total: segment().total })}
                  </span>
                  <span class="replay-chip__time">{segment().startedAt}</span>
                </div>
              </div>

              <MediaControls
                class="replay-transport"
                label={t('driveReplayTransport')}
                playLabel={t('driveReplayPlay')}
                pauseLabel={t('driveReplayPause')}
                seekLabel={t('driveReplaySeek')}
                valueText={t('driveReplayPosition', {
                  time: formatReplayTime(timeSec()),
                  duration: formatReplayTime(segment().durationSec),
                })}
                currentTime={timeSec()}
                duration={segment().durationSec}
                playing={playing()}
                onTogglePlay={togglePlay}
                onSeek={seekTo}
                onSeekingChange={changeSeeking}
                seekRef={(input) => { seekControl = input; }}
                previous={
                  <IconButton
                    label={t('driveReplayPrev')}
                    disabled={!segment().prevId}
                    onClick={() => goSegment(segment().prevId)}
                  >
                    <IconSkipPrevious class="cw-icon" />
                  </IconButton>
                }
                next={
                  <IconButton
                    label={t('driveReplayNext')}
                    disabled={!segment().nextId}
                    onClick={() => goSegment(segment().nextId)}
                  >
                    <IconSkipNext class="cw-icon" />
                  </IconButton>
                }
                actions={
                  <>
                    <PlaybackRateButton rate={rate} variant="secondary" class="replay-speed" />
                    <span class="replay-hud-toggle">
                      <ToggleSwitch
                        checked={settings().replayHudVisible}
                        onChange={setReplayHudVisible}
                        label={t('driveReplayHud')}
                      />
                      <span>{t('driveHudLabel')}</span>
                    </span>
                  </>
                }
              />
            </section>

            <ReplayAnalysis segment={segment()} timeSec={timeSec()} onSeek={seekEvent} />
          </div>
        )}
      </Show>
    </div>
  );
}
