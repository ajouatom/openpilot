import { createEffect, createMemo, createSignal, Show } from 'solid-js';
import type { PreferencesSource } from '@carrot/device-entry';
import type { DashcamSegment, DashcamSources } from '@carrot/protocol';
import { uploadLabels } from '../upload/labels';
import { downloadLabels } from '../download/labels';
import {
  ActionMenu, Button, Dialog, IconButton, IconCollapse, IconDownload, IconExpand, IconReset,
  IconSkipNext, IconSkipPrevious, MediaControls, SelectField, Spinner,
} from '@carrot/ui';
import {
  createPlaybackRate, createPlaybackVisibility, formatClock, formatLocalDateTime, formatScreenDuration, replayClock,
} from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { preferenceLabels } from '../../preferences/labels';
import type { Playlist } from '../playlist';
import type { Labels } from '../labels';
import { AnalysisPanel } from './AnalysisPanel';
import { RecordedHud } from './RecordedHud';
import { sampleAt, type ReplayTab } from './data';
import { attachVideo, getSources, readTimeline } from './session';
import '../../../pages/logs/ui/log-video-player.css';

function createAnalysis(sources: () => DashcamSources | undefined) {
  const [result, setResult] = createSignal<Awaited<ReturnType<typeof readTimeline>>>();
  const [error, setError] = createSignal(false);
  // Both views share the same decoded segment. Cancel in-flight reads if neither is visible.
  createEffect(sources, files => {
    if (!files || result()) return;
    const request = new AbortController();
    setError(false);
    void readTimeline(files, request.signal).then(data => {
      if (request.signal.aborted) return;
      if (data) setResult(data);
      else setError(true);
    }).catch(() => { if (!request.signal.aborted) setError(true); });
    return () => request.abort();
  });
  return { result, error, reset: () => { setResult(undefined); setError(false); } };
}

export function SegmentPlayer(props: {
  item: DashcamSegment; playlist?: Playlist; startMs?: number; download?: () => void; upload?: () => void;
  t: Labels; locale: Locale; source: PreferencesSource; close: () => void;
}) {
  const queue = props.playlist;
  const clips = () => queue?.clips() ?? [];
  const multiple = () => clips().length > 1;
  const index = createMemo(() => clips().findIndex(clip => clip.segment === props.item.segment));
  const counter = () => [index() + 1, clips().length].join(' / ');
  const options = createMemo(() => clips().map((clip, i) => ({
    value: clip.segment, label: [i + 1, formatClock(clip.start)].filter(Boolean).join(' · '),
  })));
  function step(delta: number) {
    const target = clips()[index() + delta];
    if (target) queue?.select(target.segment);
  }
  const [logs, setLogs] = createSignal<DashcamSources>();
  const [ready, setReady] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [playing, setPlaying] = createSignal(false);
  const [expanded, setExpanded] = createSignal(false);
  const [analysis, setAnalysis] = createSignal(false);
  const [showHud, setShowHud] = createSignal<boolean>();
  const [selectedTab, setTab] = createSignal<ReplayTab>();
  const [position, setPosition] = createSignal(0);
  const [duration, setDuration] = createSignal(0);
  let video!: HTMLVideoElement;
  const rate = createPlaybackRate(value => { video.playbackRate = value; });
  const hud = () => showHud() ?? props.source.data()?.replay_hud_visible ?? false;
  const tab = () => selectedTab() ?? props.source.data()?.replay_insights_tab ?? 'events';
  const panel = () => analysis() && !!logs() && !expanded() && !failed();
  const active = createMemo(() => ready() && !failed() && (hud() || panel()) ? logs() : undefined);
  const { result, error, reset } = createAnalysis(active);
  const sample = createMemo(() => {
    const samples = result()?.timeline.samples;
    return active() && samples ? sampleAt(samples, position()) : undefined;
  });
  const title = () => props.item.start ? formatLocalDateTime(props.item.start) : props.t.segment(props.item.index + 1);
  const heading = () => {
    if (!props.item.start) return title();
    const [date, clock] = title().split(' ');
    return <><span class="log-player__date">{date} </span>{clock}</>;
  };
  const sync = () => setPosition(Math.round(video.currentTime * 1000));
  const seek = (ms: number) => { video.currentTime = Math.max(0, Math.min(ms, duration())) / 1000; };
  let pending: number | undefined;
  const watch = () => {
    pending = video.requestVideoFrameCallback((_, frame) => {
      if (!video.seeking) setPosition(Math.round(frame.mediaTime * 1000));
      watch();
    });
  };
  createEffect(active, files => {
    if (!files) return;
    sync();
    if (typeof video.requestVideoFrameCallback !== 'function') return;
    watch();
    return () => {
      if (pending !== undefined) video.cancelVideoFrameCallback(pending);
      pending = undefined;
    };
  });

  const fail = () => { setFailed(true); setExpanded(false); };
  const play = () => {
    const segment = props.item.segment;
    void video.play().catch((reason: DOMException) => {
      if (video.isConnected && props.item.segment === segment && reason.name !== 'NotAllowedError' && reason.name !== 'AbortError') fail();
    });
  };
  const toggle = () => video.paused ? play() : video.pause();
  let resume = false;
  const drag = (start: boolean) => {
    if (start) {
      resume = !video.paused;
      video.pause();
    } else if (resume) play();
  };
  const { quiet, reveal } = createPlaybackVisibility(() => expanded() && playing() && !failed());
  // Retain the dialog, focus and viewing preferences. A new clip owns its media and timeline.
  createEffect(() => props.item.segment, segment => {
    const request = new AbortController();
    setReady(false);
    setFailed(false);
    setPlaying(false);
    setLogs(undefined);
    setPosition(0);
    setDuration(0);
    reset();
    resume = false;
    void getSources(segment, request.signal).then(sources => {
      if (request.signal.aborted) return;
      if (sources.files.some(entry => entry.kind === 'rlog' || entry.kind === 'qlog')) setLogs(sources);
      return attachVideo(video, sources, request.signal);
    }).catch(() => { if (!request.signal.aborted) fail(); });
    return () => request.abort();
  });
  const action = () => playing() ? props.t.pause : props.t.play;
  const second = () => Math.floor(position() / 1000);
  const menu = () => [
    { label: props.t.analysis, checked: analysis(), onSelect: () => setAnalysis(!analysis()) },
    { label: preferenceLabels[props.locale].hud, checked: hud(), onSelect: () => setShowHud(!hud()) },
    ...(props.upload ? [{
      label: uploadLabels[props.locale].send,
      onSelect: () => { video.pause(); props.upload?.(); },
    }] : []),
  ];
  return (
    <Dialog open wide title={heading()} closeLabel={props.t.close} onClose={props.close}
      class={['device-logs__player', 'log-player', expanded() && 'log-player--expanded',
        panel() && 'log-player--analysis'].filter(Boolean).join(' ')}
      headerActions={
        <Show when={!expanded() && (multiple() || queue?.failed() || (logs() && !failed()))}>
          <div class="log-player__tools">
            <Show when={multiple()}>
              <SelectField class="log-player__segments" label={props.t.choose + ' · ' + counter()}
                triggerLabel={counter()} value={props.item.segment} options={options()}
                onChange={id => queue?.select(id)} />
            </Show>
            <Show when={queue?.failed()}>
              <IconButton label={props.t.segmentError + ' ' + props.t.retry} onClick={() => void queue?.retry()}>
                <IconReset />
              </IconButton>
            </Show>
            <Show when={logs() && !failed()}>
              <ActionMenu class="log-player__menu" label={props.t.menu} menuLabel={props.t.menu} items={menu()} />
            </Show>
          </div>
        </Show>
      }>
      <div class="log-player__stage" data-idle={quiet() ? 'true' : undefined}
        onPointerMove={event => { if (event.pointerType === 'mouse') reveal(); }} onKeyDown={reveal}>
        <div class="log-player__viewport">
          <video ref={video} playsinline autoplay aria-label={title()} hidden={failed()}
            onTimeUpdate={() => { if (pending === undefined) sync(); }} onSeeked={sync}
            onPlay={() => setPlaying(true)} onPause={() => setPlaying(false)} onEnded={sync}
            onLoadedMetadata={() => {
              video.playbackRate = rate.value();
              if (props.startMs && video.duration > 0) {
                video.currentTime = Math.min(video.duration, props.startMs / 1000);
              }
              setReady(true);
            }}
            onDurationChange={() => setDuration(Number.isFinite(video.duration) ? Math.round(video.duration * 1000) : 0)}
            onError={fail} />
          <Show when={!ready() || failed()}>
            <span class="log-player__loading" role="status">{failed() ? props.t.videoError : <><Spinner />{props.t.loading}</>}</span>
          </Show>
          <Show when={ready() && !failed()}>
            <Show when={hud() && sample()}>{reading =>
              <RecordedHud sample={reading()} video={video} locale={props.locale}
                clock={props.item.start ? replayClock(props.item.start, second()) : ''} />
            }</Show>
            <Show when={hud() && !panel() && error()}>
              <span role="status" class="log-player__hud-error">{props.t.logError}</span>
            </Show>
            <button type="button" class="log-player__surface" aria-label={action()}
              onClick={() => quiet() ? reveal() : toggle()} />
          </Show>
        </div>
        <Show when={!failed()}>
          <MediaControls label={props.t.play} playLabel={props.t.play} pauseLabel={props.t.pause} seekLabel={props.t.seek}
            disabled={!ready()} playing={playing()} currentTime={position() / 1000} duration={duration() / 1000}
            valueText={formatScreenDuration(second()) + ' / ' + formatScreenDuration(duration() / 1000)}
            onTogglePlay={toggle} onSeekingChange={drag} onSeek={seconds => seek(seconds * 1000)}
            previous={<Show when={multiple()}>
              <IconButton class="log-player__previous" label={props.t.previous} disabled={index() <= 0}
                onClick={() => step(-1)}><IconSkipPrevious /></IconButton>
            </Show>}
            next={<Show when={multiple()}>
              <IconButton class="log-player__next" label={props.t.next} disabled={index() >= clips().length - 1}
                onClick={() => step(1)}><IconSkipNext /></IconButton>
            </Show>}
            actions={<>
              <Button size="sm" variant="ghost" class="log-player__rate"
                aria-label={props.t.speed + ' ' + rate.value() + '×'} onClick={rate.cycle}>{rate.value()}×</Button>
              <Show when={props.download}>
                <IconButton label={downloadLabels[props.locale].save} aria-haspopup="dialog" onClick={() => {
                  video?.pause();
                  props.download?.();
                }}>
                  <IconDownload class="cw-icon" />
                </IconButton>
              </Show>
              <IconButton label={expanded() ? props.t.collapse : props.t.expand} onClick={() => setExpanded(!expanded())}>
                {expanded() ? <IconCollapse /> : <IconExpand />}
              </IconButton>
            </>} />
        </Show>
      </div>
      <Show when={panel()}>
        <aside class="replay-side" aria-label={props.t.analysis}>
          <Show when={result()} fallback={<span role="status">{error() ? props.t.logError : <><Spinner />{props.t.loading}</>}</span>}>
            {loaded => <AnalysisPanel locale={props.locale} kind={loaded().kind} data={loaded().timeline}
              position={position()} duration={duration()} sample={sample()} tab={tab()} onTab={setTab} seek={seek} />}
          </Show>
        </aside>
      </Show>
    </Dialog>
  );
}
