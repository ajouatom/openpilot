import { createEffect, createMemo, createSignal, onCleanup, Show } from 'solid-js';
import type { ScreenRecording } from '@carrot/protocol';
import {
  Button, Dialog, IconButton, IconCollapse, IconExpand, IconSkipNext, IconSkipPrevious, MediaControls, Spinner,
} from '@carrot/ui';
import { createPlaybackRate, createPlaybackVisibility, formatScreenDuration } from '@/entities/logs/presentation';
import { ScreenDownload } from '@/shared/ui/screen-card';
import { LoadingDelay } from '@/shared/ui/loading';
import type { Player } from '../LogsView';
import { keepPlayerFocus } from '../focus';
import { recordingUrl } from './catalog';
import { attachSource } from '../replay/session';
import { downloadFile } from './format';
import type { RecordingLabels } from './labels';
import '../../../pages/logs/ui/log-video-player.css';

export function RecordingPlayer(props: {
  item: ScreenRecording; queue: ScreenRecording[]; canDownload: boolean; posters: boolean; t: RecordingLabels; player: Player;
}) {
  const file = () => props.item;
  const index = createMemo(() => props.queue.findIndex(item => item.id === file().id));
  const [playing, setPlaying] = createSignal(false);
  const [waiting, setWaiting] = createSignal(true);
  const [failed, setFailed] = createSignal(false);
  const [expanded, setExpanded] = createSignal(false);
  const [position, setPosition] = createSignal(0);
  const [duration, setDuration] = createSignal(0);
  const { quiet, reveal } = createPlaybackVisibility(() => expanded() && playing() && !waiting() && !failed());
  let video!: HTMLVideoElement;
  let stage!: HTMLDivElement;
  let request: AbortController | undefined;
  let resume = false;
  let advance = true;
  const rate = createPlaybackRate(value => { video.playbackRate = value; });
  const play = () => {
    if (!video.hasAttribute('src')) return;
    const current = request;
    void video.play().catch((error: DOMException) => {
      if (current !== request || !video.isConnected || error.name === 'AbortError') return;
      setWaiting(false);
      if (error.name !== 'NotAllowedError') setFailed(true);
    });
  };
  const toggle = () => video.paused ? play() : video.pause();
  const drag = (start: boolean) => {
    if (start) {
      resume = !video.paused;
      video.pause();
    } else if (resume && !video.ended) play();
  };
  const step = (delta: number) => {
    const next = props.queue[index() + delta];
    if (index() < 0 || !next) return;
    props.player.change(next.id);
  };
  keepPlayerFocus(index, () => stage);
  const load = (item: ScreenRecording) => {
    // A file chosen while paused stays paused.
    const start = advance || playing();
    advance = false;
    request?.abort();
    const { signal } = request = new AbortController();
    resume = false;
    setPosition(0);
    setDuration(0);
    setPlaying(false);
    setWaiting(true);
    setFailed(false);
    const source = item.ext === 'ts' && !video.canPlayType('video/mp2t')
      ? { id: item.id, size: item.size } : recordingUrl(item.id, 'video');
    void attachSource(video, source, signal).then(() => {
      if (start && !signal.aborted) play();
    }).catch(() => {
      if (!signal.aborted) setFailed(true);
    });
  };
  createEffect(() => file().id, () => load(file()));
  onCleanup(() => request?.abort());

  const save = () => (
    <Show when={props.canDownload}>
      <ScreenDownload compact name={file().name} file={downloadFile(file(), props.t)} />
    </Show>
  );
  return (
    <Dialog open wide backBehavior="route" title={file().name} closeLabel={props.t.close} onClose={props.player.close}
      class={expanded() ? 'log-player log-player--expanded' : 'log-player'}>
      <div ref={stage} class="log-player__stage" data-idle={quiet() ? 'true' : undefined}
        onPointerMove={event => { if (event.pointerType === 'mouse') reveal(); }} onKeyDown={reveal}>
        <div class="log-player__viewport">
          <video ref={video} aria-label={file().name} playsinline poster={props.posters ? recordingUrl(file().id, 'thumbnail') : undefined}
            onLoadedMetadata={() => { video.playbackRate = rate.value(); }}
            onDurationChange={() => setDuration(Number.isFinite(video.duration) ? video.duration : 0)}
            onPlaying={() => { setPlaying(true); setWaiting(false); }}
            onPause={() => setPlaying(false)} onTimeUpdate={() => setPosition(video.currentTime)}
            onWaiting={() => setWaiting(true)} onCanPlay={() => setWaiting(false)}
            onError={() => setFailed(true)} />
          <Show when={!failed()}>
            <Show when={waiting()}>
              <LoadingDelay>
                <span class="log-player__loading" role="status" aria-label={props.t.loadingVideo}><Spinner /></span>
              </LoadingDelay>
            </Show>
            <button type="button" class="log-player__surface" aria-label={playing() ? props.t.pause : props.t.play}
              onClick={() => quiet() ? reveal() : toggle()} />
          </Show>
        </div>
        <Show when={!failed()} fallback={
          <div class="log-player__failure">
            <p role="alert">{props.t.videoError}</p>
            <Button size="sm" onClick={() => { advance = true; load(file()); }}>{props.t.retry}</Button>
            <Show when={index() >= 0 && index() < props.queue.length - 1}>
              <Button size="sm" onClick={() => { advance = true; step(1); }}>{props.t.skip}</Button>
            </Show>
            {save()}
            <Show when={expanded()}><Button size="sm" onClick={() => setExpanded(false)}>{props.t.collapse}</Button></Show>
          </div>
        }>
          <MediaControls label={props.t.playback} playLabel={props.t.play} pauseLabel={props.t.pause} seekLabel={props.t.seek}
            playing={playing()} currentTime={position()} duration={duration()}
            valueText={props.t.position(formatScreenDuration(Math.floor(position())), formatScreenDuration(duration()))}
            onTogglePlay={toggle} onSeekingChange={drag} onSeek={seconds => { video.currentTime = seconds; }}
            previous={
              <IconButton label={props.t.previous} disabled={index() <= 0} onClick={() => step(-1)}><IconSkipPrevious /></IconButton>
            }
            next={
              <IconButton label={props.t.next} disabled={index() < 0 || index() === props.queue.length - 1}
                onClick={() => step(1)}><IconSkipNext /></IconButton>
            }
            actions={<>
              <Button size="sm" variant="ghost" class="log-player__rate"
                aria-label={props.t.speed + ' ' + rate.value() + '×'} onClick={rate.cycle}>{rate.value()}×</Button>
              {save()}
              <IconButton label={expanded() ? props.t.collapse : props.t.expand} onClick={() => setExpanded(!expanded())}>
                {expanded() ? <IconCollapse /> : <IconExpand />}
              </IconButton>
            </>} />
        </Show>
      </div>
    </Dialog>
  );
}
