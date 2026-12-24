import { createEffect, createMemo, createSignal, Show } from 'solid-js';
import type { PreferencesSource } from '@carrot/device-entry';
import { dashcamFrameUrl, dashcamVideoUrl, type DashcamSegment, type DashcamSources } from '@carrot/protocol';
import { downloadLabels } from '../download/labels';
import {
  ActionMenu, type ActionMenuItem, Button, Dialog, IconButton, IconCollapse, IconDownload, IconExpand, IconReset,
  IconSkipNext, IconSkipPrevious, MediaControls, SelectField, Spinner, Toast,
} from '@carrot/ui';
import {
  createPlaybackRate, createPlaybackVisibility, formatClock, formatLocalDateTime, formatScreenDuration, replayClock,
} from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import type { Transfer } from '../catalog';
import type { Player } from '../LogsView';
import { keepPlayerFocus } from '../focus';
import type { Playlist } from '../playlist';
import type { SegmentSelection } from '../snapshot';
import type { Labels } from '../labels';
import { AnalysisPanel } from './AnalysisPanel';
import { RecordedHud } from './RecordedHud';
import { sampleAt, type ReplayTab } from './data';
import { attachVideo, getSources, readTimeline } from './session';
import '../../../pages/logs/ui/log-video-player.css';

function createAnalysis(sources: () => DashcamSources | undefined) {
  const [result, setResult] = createSignal<Awaited<ReturnType<typeof readTimeline>>>();
  const [error, setError] = createSignal(false);
  const [attempt, retry] = createSignal(0);
  // Both views share the same decoded segment. Cancel in-flight reads if neither is visible.
  createEffect(() => ({ files: sources(), attempt: attempt() }), ({ files }) => {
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
  return { result, error, retry: () => retry(n => n + 1), reset: () => { setResult(undefined); setError(false); } };
}

type Open = (transfer: Transfer<SegmentSelection>) => void;

export function SegmentPlayer(props: {
  item: DashcamSegment; playlist: Playlist; convert: boolean; download?: Open; upload?: Open;
  t: Labels; locale: Locale; source: PreferencesSource; message: string; player: Player; posters: boolean;
  /** Another dialog is open over the player. */
  covered: boolean;
}) {
  const queue = props.playlist;
  const { player } = props;
  const clips = queue.clips;
  const index = createMemo(() => clips().findIndex(clip => clip.segment === props.item.segment));
  const counter = () => [index() + 1, clips().length].join(' / ');
  const options = createMemo(() => clips().map((clip, i) => ({
    value: clip.segment, label: [i + 1, formatClock(clip.start)].filter(Boolean).join(' · '),
  })));
  const select = (segment: string) => player.change(segment, analysis());
  function step(delta: number) {
    const target = clips()[index() + delta];
    if (index() < 0 || !target) return;
    select(target.segment);
  }
  keepPlayerFocus(index, () => stage);
  const following = () => index() >= 0 && index() < clips().length - 1;
  const [logs, setLogs] = createSignal<DashcamSources>();
  const [ready, setReady] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [waiting, setWaiting] = createSignal(true);
  const [playing, setPlaying] = createSignal(false);
  const [expanded, setExpanded] = createSignal(false);
  const analysis = () => !!player.link().analysis;
  const [continuous, setContinuous] = createSignal(false);
  const [attempt, setAttempt] = createSignal(0);
  // Where the next loaded file starts: the address, or the place where it failed.
  let startAt = 0;
  let advance = true;
  const [showHud, setShowHud] = createSignal<boolean>();
  const [selectedTab, setTab] = createSignal<ReplayTab>();
  const [position, setPosition] = createSignal(0);
  const [duration, setDuration] = createSignal(0);
  let video!: HTMLVideoElement;
  let stage!: HTMLDivElement;
  const rate = createPlaybackRate(value => { video.playbackRate = value; });
  const saveView = (field: 'replay_hud_visible' | 'replay_insights_tab', value: boolean | ReplayTab) => {
    if (props.source.writable()) void props.source.save(field, value as never);
  };
  const hud = () => showHud() ?? props.source.data()?.replay_hud_visible ?? false;
  const tab = () => selectedTab() ?? props.source.data()?.replay_insights_tab ?? 'events';
  const panel = () => analysis() && !!logs() && !expanded() && !failed();
  const active = createMemo(() => ready() && !failed() && (hud() || panel()) ? logs() : undefined);
  const { result, error, retry, reset } = createAnalysis(active);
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

  const fail = () => { setPlaying(false); setWaiting(false); setFailed(true); };
  const reload = () => {
    startAt = position() || startAt;
    advance = true;
    setAttempt(n => n + 1);
  };
  // A short stacked dialog can open the panel entirely below the fold. Reveal it once.
  createEffect(panel, open => {
    const frame = requestAnimationFrame(() => {
      const body = stage.parentElement;
      if (body && body.scrollHeight > body.clientHeight) body.scrollTop = open ? body.scrollHeight : 0;
    });
    return () => cancelAnimationFrame(frame);
  });
  const play = () => {
    if (!video.hasAttribute('src')) return;
    const segment = props.item.segment;
    void video.play().catch((reason: DOMException) => {
      if (!video.isConnected || props.item.segment !== segment || reason.name === 'AbortError') return;
      setWaiting(false);
      if (reason.name !== 'NotAllowedError') fail();
    });
  };
  let paused = false;
  createEffect(() => props.covered, covered => {
    if (covered) {
      paused = !video.paused;
      video.pause();
    } else if (paused) {
      paused = false;
      if (video.isConnected) play();
    }
  });
  const toggle = () => video.paused ? play() : video.pause();
  let resume = false;
  const drag = (start: boolean) => {
    if (start) {
      resume = !video.paused;
      video.pause();
    } else if (resume && !video.ended) play();
  };
  const { quiet, reveal } = createPlaybackVisibility(() => expanded() && playing() && !waiting() && !failed());
  // Retain the dialog, focus and viewing preferences. A new clip owns its media and timeline.
  createEffect(() => ({ segment: props.item.segment, attempt: attempt() }), ({ segment }, previous) => {
    const request = new AbortController();
    // A clip chosen while paused stays paused.
    const start = advance || playing();
    advance = false;
    if (previous?.segment !== segment) startAt = (player.link().at ?? 0) * 1000;
    setWaiting(true);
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
      return attachVideo(video, sources, props.convert, request.signal).then(() => {
        if (start && !request.signal.aborted) play();
      });
    }).catch(() => { if (!request.signal.aborted) fail(); });
    return () => request.abort();
  });
  const action = () => playing() ? props.t.pause : props.t.play;
  const second = () => Math.floor(position() / 1000);
  const transfer = (open?: Open) => {
    const source = queue.capture();
    if (!open || !source) return;
    const label = [props.t.segment(props.item.index + 1), props.item.start && formatLocalDateTime(props.item.start)]
      .filter(Boolean).join(' · ');
    open({ source, label, single: true });
  };
  const menu = () => {
    const items: ActionMenuItem[] = [];
    if (logs() && !failed()) items.push(
      { label: props.t.analysis, checked: analysis(), onSelect: () => player.change(props.item.segment, !analysis()) },
      { label: props.t.hud, checked: hud(), onSelect: () => {
        const visible = !hud();
        setShowHud(visible);
        saveView('replay_hud_visible', visible);
      } },
    );
    if (clips().length > 1) items.push({
      label: props.t.continuous, checked: continuous(), onSelect: () => setContinuous(!continuous()),
    });
    // Without the full log there is nothing the server accepts.
    if (props.upload && logs()?.files.some(file => file.kind === 'rlog')) items.push({
      label: props.t.sendCurrent, separatorBefore: items.length > 0, onSelect: () => transfer(props.upload),
    });
    return items;
  };
  const name = () => props.item.segment + '.mp4';
  const save = () => (
    <Show when={props.convert} fallback={
      <Show when={props.download}>
        <IconButton class="log-player__save" label={downloadLabels[props.locale].file(name())} aria-haspopup="dialog"
          onClick={() => transfer(props.download)}>
          <IconDownload class="cw-icon" />
        </IconButton>
      </Show>
    }>
      <a class="cw-icon-btn log-player__save" href={dashcamVideoUrl(props.item.segment)} download={name()}
        title={downloadLabels[props.locale].save} aria-label={downloadLabels[props.locale].file(name())}>
        <IconDownload class="cw-icon" />
      </a>
    </Show>
  );
  const restore = () => (
    <IconButton label={expanded() ? props.t.collapse : props.t.expand} onClick={() => setExpanded(!expanded())}>
      {expanded() ? <IconCollapse /> : <IconExpand />}
    </IconButton>
  );
  return (
    <Dialog open wide backBehavior="route" title={heading()} closeLabel={props.t.close} onClose={player.close}
      class={['device-logs__player', 'log-player', expanded() && 'log-player--expanded',
        panel() && 'log-player--analysis'].filter(Boolean).join(' ')}
      headerActions={
        <Show when={!expanded()}>
          <div class="log-player__tools">
            <Show when={index() >= 0}>
              <SelectField class="log-player__segments" label={props.t.choose + ' · ' + counter()}
                triggerLabel={counter()} value={props.item.segment} options={options()}
                onChange={select} />
            </Show>
            <Show when={queue.failed()}>
              <IconButton label={props.t.segmentError + ' ' + props.t.retry} onClick={queue.retry}>
                <IconReset />
              </IconButton>
            </Show>
            <Show when={menu().length}>
              <ActionMenu class="log-player__menu" label={props.t.menu} menuLabel={props.t.actions} items={menu()} />
            </Show>
          </div>
        </Show>
      }>
      <div ref={stage} class="log-player__stage" data-idle={quiet() ? 'true' : undefined}
        onPointerMove={event => { if (event.pointerType === 'mouse') reveal(); }} onKeyDown={reveal}>
        <div class="log-player__viewport">
          <video ref={video} playsinline aria-label={name()} hidden={failed()}
            poster={props.posters ? dashcamFrameUrl(props.item.segment, 'thumbnail') : undefined}
            onTimeUpdate={() => { if (pending === undefined) sync(); }} onSeeked={sync}
            onPlaying={() => { setPlaying(true); setWaiting(false); }} onWaiting={() => setWaiting(true)}
            onCanPlay={() => setWaiting(false)} onPause={() => setPlaying(false)} onEnded={() => {
              sync();
              if (!continuous() || props.covered) return;
              advance = true;
              step(1);
            }}
            onLoadedMetadata={() => {
              video.playbackRate = rate.value();
              if (startAt && video.duration > 0) video.currentTime = Math.min(video.duration, startAt / 1000);
              startAt = 0;
              setReady(true);
            }}
            onDurationChange={() => setDuration(Number.isFinite(video.duration) ? Math.round(video.duration * 1000) : 0)}
            onError={fail} />
          <Show when={waiting() && !failed()}>
            <LoadingDelay>
              <span class="log-player__loading" role="status" aria-label={props.t.loadingVideo}><Spinner /></span>
            </LoadingDelay>
          </Show>
          <Show when={!failed()}>
            <Show when={hud() && sample()}>{reading =>
              <RecordedHud sample={reading()} video={video} locale={props.locale}
                clock={props.item.start ? replayClock(props.item.start, second()) : ''} />
            }</Show>
            <Show when={hud() && !panel() && error()}>
              <div class="log-player__hud-error">
                <span role="alert">{props.t.logError}</span>
                <Button size="sm" onClick={retry}>{props.t.retry}</Button>
              </div>
            </Show>
            <button type="button" class="log-player__surface" aria-label={action()}
              onClick={() => quiet() ? reveal() : toggle()} />
          </Show>
        </div>
        <Show when={!failed()} fallback={
          <div class="log-player__failure">
            <p role="alert">{props.t.videoError}</p>
            <Button size="sm" onClick={reload}>{props.t.retry}</Button>
            <Show when={following()}><Button size="sm" onClick={() => { advance = true; step(1); }}>{props.t.skip}</Button></Show>
            {save()}
            <Show when={expanded()}><Button size="sm" onClick={() => setExpanded(false)}>{props.t.collapse}</Button></Show>
          </div>
        }>
          <MediaControls label={props.t.playback} playLabel={props.t.play} pauseLabel={props.t.pause} seekLabel={props.t.seek}
            playing={playing()} currentTime={position() / 1000} duration={duration() / 1000}
            valueText={props.t.position(formatScreenDuration(second()), formatScreenDuration(duration() / 1000))}
            onTogglePlay={toggle} onSeekingChange={drag} onSeek={seconds => seek(seconds * 1000)}
            previous={
              <IconButton class="log-player__previous" label={props.t.previous} disabled={index() <= 0}
                onClick={() => step(-1)}><IconSkipPrevious /></IconButton>
            }
            next={
              <IconButton class="log-player__next" label={props.t.next} disabled={!following()}
                onClick={() => step(1)}><IconSkipNext /></IconButton>
            }
            actions={<>
              <Button size="sm" variant="ghost" class="log-player__rate"
                aria-label={props.t.speed + ' ' + rate.value() + '×'} onClick={rate.cycle}>{rate.value()}×</Button>
              {save()}
              {restore()}
            </>} />
        </Show>
      </div>
      <Show when={panel()}>
        <Show when={result()} fallback={
          <div class="log-player__status">
            <Show when={error()} fallback={
              <LoadingDelay><span role="status"><Spinner size="sm" /> {props.t.loadingLog}</span></LoadingDelay>
            }>
              <span role="alert">{props.t.logError}</span>
              <Button size="sm" onClick={retry}>{props.t.retry}</Button>
            </Show>
          </div>
        }>
          {loaded => (
            <aside class="replay-side" aria-label={props.t.analysis}>
              <AnalysisPanel locale={props.locale} data={loaded().timeline}
                position={position()} duration={duration()} sample={sample()} tab={tab()} seek={(ms, jump) => {
                  seek(ms);
                  if (jump) stage.querySelector('.cw-media-controls__progress')?.scrollIntoView({ block: 'nearest', inline: 'nearest' });
                }}
                onTab={value => { setTab(value); saveView('replay_insights_tab', value); }} />
            </aside>
          )}
        </Show>
      </Show>
      <Show when={props.message}><Toast message={props.message} /></Show>
    </Dialog>
  );
}
