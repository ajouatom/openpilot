import { createEffect, createMemo, createSignal, onCleanup, Show } from 'solid-js';
import type { ScreenRecording } from '@carrot/protocol';
import {
  Button, Dialog, IconButton, IconCollapse, IconExpand, IconSkipNext, IconSkipPrevious, MediaControls, Spinner,
} from '@carrot/ui';
import { createPlaybackRate, createPlaybackVisibility, formatScreenDuration } from '@/entities/logs/presentation';
import { ScreenDownload } from '@/shared/ui/screen-card';
import { recordingUrl } from './catalog';
import { attachSource } from '../replay/session';
import { downloadFile } from './format';
import type { RecordingLabels } from './labels';
import '../../../pages/logs/ui/log-video-player.css';

export function RecordingPlayer(props: {
  item: ScreenRecording; queue: ScreenRecording[]; canDownload: boolean; t: RecordingLabels; close: () => void;
}) {
  const [file, setFile] = createSignal(props.item);
  const index = createMemo(() => props.queue.findIndex(item => item.id === file().id));
  const [playing, setPlaying] = createSignal(false);
  const [waiting, setWaiting] = createSignal(true);
  const [failed, setFailed] = createSignal(false);
  const [expanded, setExpanded] = createSignal(false);
  const [position, setPosition] = createSignal(0);
  const [duration, setDuration] = createSignal(0);
  const { quiet, reveal } = createPlaybackVisibility(() => expanded() && playing() && !waiting() && !failed());
  let video!: HTMLVideoElement;
  let request: AbortController | undefined;
  let resume = false;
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
  const load = (item: ScreenRecording) => {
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
      if (!signal.aborted) play();
    }).catch(() => {
      if (!signal.aborted) setFailed(true);
    });
  };
  createEffect(file, load);
  onCleanup(() => request?.abort());

  const save = () => (
    <Show when={props.canDownload}>
      <ScreenDownload compact name={file().name} file={downloadFile(file(), props.t.download)} />
    </Show>
  );
  return (
    <Dialog open wide title={file().name} closeLabel={props.t.close} onClose={props.close}
      class={expanded() ? 'log-player log-player--expanded' : 'log-player'}>
      <div class="log-player__stage" data-idle={quiet() ? 'true' : undefined}
        onPointerMove={event => { if (event.pointerType === 'mouse') reveal(); }} onKeyDown={reveal}>
        <div class="log-player__viewport">
          <video ref={video} aria-label={file().name} playsinline
            onLoadedMetadata={() => { video.playbackRate = rate.value(); }}
            onDurationChange={() => setDuration(Number.isFinite(video.duration) ? video.duration : 0)}
            onPlaying={() => { setPlaying(true); setWaiting(false); }}
            onPause={() => setPlaying(false)} onTimeUpdate={() => setPosition(video.currentTime)}
            onWaiting={() => setWaiting(true)} onCanPlay={() => setWaiting(false)}
            onError={() => setFailed(true)} />
          <Show when={!failed()}>
            <Show when={waiting()}><span class="log-player__loading" role="status"><Spinner />{props.t.loading}</span></Show>
            <button type="button" class="log-player__surface" aria-label={playing() ? props.t.pause : props.t.play}
              onClick={() => quiet() ? reveal() : toggle()} />
          </Show>
        </div>
        <Show when={!failed()} fallback={
          <div class="log-player__failure">
            <p role="alert">{props.t.videoError}</p>
            <Button size="sm" onClick={() => load(file())}>{props.t.retry}</Button>
            {save()}
            <Show when={expanded()}><Button size="sm" onClick={() => setExpanded(false)}>{props.t.collapse}</Button></Show>
          </div>
        }>
          <MediaControls label={props.t.play} playLabel={props.t.play} pauseLabel={props.t.pause} seekLabel={props.t.seek}
            playing={playing()} currentTime={position()} duration={duration()}
            valueText={formatScreenDuration(Math.floor(position())) + ' / ' + formatScreenDuration(duration())}
            onTogglePlay={toggle} onSeekingChange={drag} onSeek={seconds => { video.currentTime = seconds; }}
            previous={<Show when={props.queue.length > 1}>
              <IconButton label={props.t.previous} disabled={index() <= 0}
                onClick={() => setFile(props.queue[index() - 1])}><IconSkipPrevious /></IconButton>
            </Show>}
            next={<Show when={props.queue.length > 1}>
              <IconButton label={props.t.next} disabled={index() < 0 || index() === props.queue.length - 1}
                onClick={() => setFile(props.queue[index() + 1])}><IconSkipNext /></IconButton>
            </Show>}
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
