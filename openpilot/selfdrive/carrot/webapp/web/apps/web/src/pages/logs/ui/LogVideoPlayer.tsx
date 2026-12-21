import { Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import {
  ActionMenu, type ActionMenuItem, Button, Dialog, IconButton, IconCollapse, IconDownload, IconExpand, IconSkipNext,
  IconSkipPrevious, MediaControls, SelectField, Spinner, Toast,
} from '@carrot/ui';
import {
  loadReplaySegment, recordedSegment, reloadReplaySegment, replaySegment, replayStatus, replayTelemetryAt,
} from '@/entities/drive-replay';
import { formatClock, formatLocalDateTime, formatScreenDuration, type LogClip } from '@/entities/logs';
import { setReplayHudVisible, webSettings } from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { STAGE_CONTROLS_IDLE_MS } from '@/shared/lib';
import { ReplayHud } from '@/widgets/drive-workspace';
import { createToast } from '@/shared/lib/toast';
import { LogSendDialog, transferMessage } from './LogSendDialog';
import { LoadingDelay } from '@/shared/ui/loading';
import { PlaybackRateButton, createPlaybackRate, replayClock } from './ReplayPlayback';
import { ReplayAnalysis } from './ReplayAnalysis';
import './log-video-player.css';

interface PlayerProps {
  startSec?: number;
  queue: readonly LogClip[];
  index: number;
  dashcam: boolean;
  analysis: boolean;
  onPlay: (id: string, analysis?: boolean) => void;
  onClose: () => void;
}

export function LogVideoPlayer(props: PlayerProps) {
  const clip = () => props.queue[props.index];
  const [continuous, setContinuous] = createSignal(false);
  const [expanded, setExpanded] = createSignal(false);
  const analysis = () => Boolean(props.dashcam && props.analysis && clip()?.replaySegmentId);
  const title = () => {
    const item = clip();
    if (!item || !props.dashcam) return item?.name ?? '';
    const [date, clock] = formatLocalDateTime(item.startEpoch).split(' ');
    return <><span class="log-player__date">{date} </span>{clock}</>;
  };
  const position = () => [props.index + 1, props.queue.length].join(' / ');
  const options = createMemo(() => props.queue.map((item, index) => ({
    value: item.id, label: [index + 1, formatClock(item.startEpoch)].join(' · '),
  })));
  const selectClip = (id: string) => {
    const item = props.queue.find((entry) => entry.id === id);
    if (item) props.onPlay(id, analysis() && Boolean(item.replaySegmentId));
  };
  const [sendOpen, setSendOpen] = createSignal(false);
  const toast = createToast();
  const dismiss = () => setSendOpen(false);
  const showHud = () => Boolean(props.dashcam && clip()?.replaySegmentId && webSettings().replayHudVisible);
  const menuItems = (): ActionMenuItem[] => {
    const items: ActionMenuItem[] = [];
    if (clip()?.replaySegmentId) {
      items.push(
        { label: t('driveReplayInsights'), checked: analysis(), onSelect: () => props.onPlay(clip().id, !analysis()) },
        { label: t('driveHudLabel'), checked: showHud(), onSelect: () => setReplayHudVisible(!showHud()) },
      );
    }
    if (props.dashcam && props.queue.length > 1) {
      items.push({ label: t('rdContinuous'), checked: continuous(), onSelect: () => setContinuous(!continuous()) });
    }
    if (clip()?.segmentFolder) {
      items.push({ label: t('logsSendCurrent'), separatorBefore: true, onSelect: () => setSendOpen(true) });
    }
    return items;
  };
  createEffect(() => Boolean(clip()), (open) => {
    if (open) return;
    setExpanded(false);
    setContinuous(false);
    dismiss();
    toast.clear();
  });
  return (
    <>
      <Dialog
        backBehavior="route"
        open={Boolean(clip())}
        title={title()}
        closeLabel={t('close')}
        onClose={props.onClose}
        wide
        class={['log-player', expanded() && 'log-player--expanded',
          analysis() && !expanded() && 'log-player--analysis'].filter(Boolean).join(' ')}
        headerActions={
          <Show when={clip() && props.dashcam && !expanded()}>
            <div class="log-player__tools">
              <SelectField
                class="log-player__segments"
                label={[t('logsVideoSegments'), position()].join(' · ')}
                value={clip().id}
                triggerLabel={position()}
                options={options()}
                onChange={selectClip}
              />
              <ActionMenu class="log-player__menu" label={t('logsMoreActions')}
                menuLabel={t('logsActionMenuLabel')} items={menuItems()} />
            </div>
          </Show>
        }
      >
        <Show when={clip()}>
          <Recording
            continuous={continuous()}
            startSec={props.startSec}
            queue={props.queue}
            index={props.index}
            dashcam={props.dashcam}
            onPlay={props.onPlay}
            analysis={analysis()}
            hudEnabled={showHud()}
            covered={sendOpen()}
            expanded={expanded()}
            onExpand={() => setExpanded(!expanded())}
          />
        </Show>
        <Show when={toast.message()}><Toast message={toast.message()} /></Show>
      </Dialog>
      <LogSendDialog
        open={sendOpen()}
        segments={clip()?.segmentFolder ? [clip().segmentFolder!] : []}
        sourceLabel={clip() && [t('logsSegmentIndex', { index: props.index + 1 }), formatLocalDateTime(clip().startEpoch)].join(' · ')}
        onClose={dismiss}
        onSend={(request) => {
          dismiss();
          toast.show(transferMessage(request));
        }}
      />
    </>
  );
}

function ReplayLoadFailure(props: { segmentId: string }) {
  return (
    <>
      <span role="alert">{t(replayStatus() === 'not_found' ? 'driveReplayNotFound' : 'driveReplayLoadError')}</span>
      <Show when={replayStatus() === 'error'}>
        <Button size="sm" onClick={() => void reloadReplaySegment(props.segmentId)}>{t('retry')}</Button>
      </Show>
    </>
  );
}

/** Never replace the video element when opening or closing the analysis panel. */
function Recording(props: Omit<PlayerProps, 'onClose'> & {
  continuous: boolean;
  expanded: boolean;
  hudEnabled: boolean;
  covered: boolean;
  onExpand: () => void;
}) {
  let video!: HTMLVideoElement;
  let stage!: HTMLDivElement;
  let seekControl: HTMLInputElement | undefined;
  let resume = false;
  const clip = () => props.queue[props.index];
  const rate = createPlaybackRate((value) => { video.playbackRate = value; });
  const [playing, setPlaying] = createSignal(false);
  const [duration, setDuration] = createSignal(0);
  const [time, setTime] = createSignal(0);
  const [error, setError] = createSignal(false);
  const [waiting, setWaiting] = createSignal(true);
  const [quiet, setQuiet] = createSignal(false);
  const analysisId = () => props.analysis || props.hudEnabled ? clip()?.replaySegmentId : undefined;
  createEffect(analysisId, (id) => { if (id) void loadReplaySegment(id); });
  // In a short stacked dialog the panel may start entirely below the fold.
  // Reveal the requested surface once, without moving it on playback updates.
  createEffect(
    () => props.analysis && !props.expanded,
    (review) => {
      const frame = requestAnimationFrame(() => {
        const body = stage.parentElement;
        if (body && body.scrollHeight > body.clientHeight) body.scrollTop = review ? body.scrollHeight : 0;
      });
      return () => cancelAnimationFrame(frame);
    },
  );
  const data = createMemo(() => {
    const segment = replaySegment();
    return segment && segment.id === analysisId() ? recordedSegment(segment) : null;
  });
  const currentSecond = createMemo(() => Math.floor(time()));
  const hud = createMemo(() => {
    const segment = data();
    return segment && props.hudEnabled && replayTelemetryAt(segment, currentSecond());
  });
  let idle: number | undefined;
  const reveal = () => {
    window.clearTimeout(idle);
    setQuiet(false);
    if (props.expanded && playing() && !error() && !waiting()) {
      idle = window.setTimeout(() => setQuiet(true), STAGE_CONTROLS_IDLE_MS);
    }
  };
  createEffect(
    () => [props.expanded, playing(), waiting(), error()],
    () => { reveal(); return () => window.clearTimeout(idle); },
  );
  const download = () => (
    <a
      class="cw-icon-btn log-player__save"
      aria-label={t('logsDownloadFile', { name: clip().name })}
      title={t('logsDownload')}
      href={clip().url}
      download={clip().name}
    >
      <IconDownload />
    </a>
  );
  let loadVersion = 0;
  const play = () => {
    const version = loadVersion;
    void video.play().catch((reason: DOMException) => {
      if (version !== loadVersion || !video.isConnected || reason.name === 'AbortError') return;
      setWaiting(false);
      if (reason.name !== 'NotAllowedError') setError(true);
    });
  };
  let pausedBySheet = false;
  createEffect(() => props.covered, (covered) => {
    if (covered) {
      pausedBySheet = !video.paused;
      video.pause();
    } else if (pausedBySheet) {
      pausedBySheet = false;
      if (video.isConnected) play();
    }
  });
  const toggle = () => video.paused ? play() : video.pause();
  let targetTime = 0;
  const retry = () => {
    loadVersion++;
    targetTime = time() || targetTime;
    setError(false);
    setWaiting(true);
    video.load();
    play();
  };
  const changeSeek = (seeking: boolean) => {
    if (seeking) {
      resume = !video.paused;
      video.pause();
    } else if (resume && video.currentTime < video.duration) {
      play();
    }
  };
  const seek = (seconds: number) => {
    if (!Number.isFinite(seconds) || !Number.isFinite(video.duration)) return;
    video.currentTime = Math.max(0, Math.min(video.duration, seconds));
    setTime(video.currentTime);
  };
  const changeClip = (index: number) => {
    const next = props.queue[index];
    if (!next || index === props.index) return;
    props.onPlay(next.id, props.analysis && Boolean(next.replaySegmentId));
  };
  // Replacing a source resets the rate. Restore it when metadata arrives.
  let initial = true;
  let advance = false;
  createEffect(
    () => clip()?.id,
    (id) => {
      if (!id) return;
      const autoplay = initial || advance || playing();
      advance = false;
      loadVersion++;
      targetTime = Number.isFinite(props.startSec) ? props.startSec! : 0;
      initial = false;
      setWaiting(true);
      setError(false);
      setTime(0);
      setDuration(0);
      resume = false;
      video.src = clip().url;
      if (autoplay) play();
    },
  );
  onSettled(() => () => video.pause());

  return (
    <>
      <div
        ref={stage}
        class="log-player__stage"
        data-idle={quiet() ? 'true' : undefined}
        onPointerMove={(event) => { if (event.pointerType === 'mouse') reveal(); }}
        onKeyDown={reveal}
      >
        <div class="log-player__viewport">
          <video
            ref={video}
            aria-label={clip().name}
            playsinline
            poster={clip().poster}
            onLoadedMetadata={() => {
              setDuration(video.duration);
              if (targetTime > 0 && targetTime < video.duration) seek(targetTime);
              targetTime = 0;
              video.playbackRate = rate.value();
            }}
            onPlaying={() => { setWaiting(false); setPlaying(true); }}
            onWaiting={() => setWaiting(true)}
            onCanPlay={() => setWaiting(false)}
            onPause={() => setPlaying(false)}
            onTimeUpdate={() => setTime(video.currentTime)}
            onEnded={() => {
              setPlaying(false);
              if (props.continuous && !props.covered && props.queue[props.index + 1]) {
                advance = true;
                changeClip(props.index + 1);
              }
            }}
            onError={() => { setPlaying(false); setError(true); setWaiting(false); }}
          />
          <Show when={props.hudEnabled && !props.analysis && !data() &&
            (replayStatus() === 'error' || replayStatus() === 'not_found')}>
            <div class="log-player__hud-error">
              <ReplayLoadFailure segmentId={analysisId()!} />
            </div>
          </Show>
          <Show when={waiting() && !error()}>
            <LoadingDelay>
              <span class="log-player__loading" role="status" aria-label={t('logsVideoLoading')}><Spinner /></span>
            </LoadingDelay>
          </Show>
          <Show when={!error()}>
            <Show when={hud()}>
              {(telemetry) => (
                <ReplayHud telemetry={telemetry()} video={video}
                  clock={replayClock(clip().startEpoch, currentSecond())} />
              )}
            </Show>
            <button
              type="button"
              class="log-player__surface"
              aria-label={playing() ? t('driveReplayPause') : t('driveReplayPlay')}
              onClick={() => quiet() ? reveal() : toggle()}
            />
          </Show>
        </div>
        <Show when={!error()} fallback={
          <div class="log-player__failure">
            <p role="alert">{t('logsPlaybackError')}</p>
            <Button size="sm" onClick={retry}>{t('retry')}</Button>
            <Show when={props.queue[props.index + 1]}>
              <Button size="sm" onClick={() => { advance = true; changeClip(props.index + 1); }}>{t('rdSkip')}</Button>
            </Show>
            {download()}
            <Show when={props.expanded}>
              <Button size="sm" onClick={props.onExpand}>{t('logsRestorePlayer')}</Button>
            </Show>
          </div>
        }>
          <MediaControls
            label={t('logsVideoPlay')}
            playLabel={t('driveReplayPlay')}
            pauseLabel={t('driveReplayPause')}
            seekLabel={t('driveReplaySeek')}
            valueText={t('driveReplayPosition', {
              time: formatScreenDuration(currentSecond()), duration: formatScreenDuration(duration()),
            })}
            playing={playing()}
            currentTime={time()}
            duration={duration()}
            onTogglePlay={toggle}
            onSeekingChange={changeSeek}
            onSeek={seek}
            seekRef={(el) => { seekControl = el; }}
            previous={
              <IconButton label={t(props.dashcam ? 'driveReplayPrev' : 'logsPreviousFile')}
                disabled={props.index === 0} onClick={() => changeClip(props.index - 1)}>
                <IconSkipPrevious />
              </IconButton>
            }
            next={
              <IconButton label={t(props.dashcam ? 'driveReplayNext' : 'logsNextFile')}
                disabled={props.index === props.queue.length - 1} onClick={() => changeClip(props.index + 1)}>
                <IconSkipNext />
              </IconButton>
            }
            actions={
              <>
                <PlaybackRateButton rate={rate} variant="ghost" class="log-player__rate" />
                {download()}
                <IconButton
                  label={props.expanded ? t('logsRestorePlayer') : t('logsExpandPlayer')}
                  class="log-player__expand"
                  onClick={props.onExpand}
                >
                  <Show when={props.expanded} fallback={<IconExpand />}><IconCollapse /></Show>
                </IconButton>
              </>
            }
          />
        </Show>
      </div>
      <Show when={props.analysis && analysisId() && !props.expanded}>
        <Show when={data()} fallback={
          <div class="log-player__status">
            <Show when={replayStatus() === 'error' || replayStatus() === 'not_found'}
              fallback={
                <LoadingDelay>
                  <span role="status"><Spinner size="sm" /> {t('driveReplayLoading')}</span>
                </LoadingDelay>
              }>
              <ReplayLoadFailure segmentId={analysisId()!} />
            </Show>
          </div>
        }>
          {(segment) => (
            <ReplayAnalysis
              segment={segment()}
              timeSec={currentSecond()}
              onSeek={(seconds, source) => {
                if (error() || !duration()) return;
                seek(seconds);
                if (source === 'jump') seekControl?.scrollIntoView({ block: 'nearest', inline: 'nearest' });
              }}
              embedded
            />
          )}
        </Show>
      </Show>
    </>
  );
}
