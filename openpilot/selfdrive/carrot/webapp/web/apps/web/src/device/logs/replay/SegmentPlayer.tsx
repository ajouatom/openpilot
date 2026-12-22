import { createSignal, onCleanup, onSettled, Show } from 'solid-js';
import type { DashcamSegment, DashcamSources } from '@carrot/protocol';
import { Dialog, Spinner } from '@carrot/ui';
import { formatLocalDateTime } from '@/entities/logs/presentation';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import type { Labels } from '../labels';
import { attachVideo, getSources, readTimeline } from './session';
import { frameAt, type Timeline } from './timeline';

function SegmentInfo(props: { sources: DashcamSources; t: Labels; position: number }) {
  const request = new AbortController();
  const [timeline, setTimeline] = createSignal<Timeline>();
  const [failed, setFailed] = createSignal(false);
  onCleanup(() => request.abort());
  onSettled(() => {
    void readTimeline(props.sources, 'replay', request.signal).then(result => {
      if (!request.signal.aborted && result) setTimeline(result.timeline);
    }).catch(() => {
      if (!request.signal.aborted) setFailed(true);
    });
  });
  const info = () => {
    const log = timeline();
    if (!log) return;
    const frame = frameAt(log, props.position);
    return [props.t.records(log.eventCount), frame && props.t.frame(frame.frameId)].filter(Boolean).join(' · ');
  };
  return (
    <Show when={info()} fallback={<span role="status">{failed() ? props.t.logError : props.t.loading}</span>}>
      <span>{info()}</span>
    </Show>
  );
}

export function SegmentPlayer(props: { item: DashcamSegment; t: Labels; close: () => void }) {
  const request = new AbortController();
  const [logs, setLogs] = createSignal<DashcamSources>();
  const [ready, setReady] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [inspect, setInspect] = createSignal(false);
  const [position, setPosition] = createSignal(0);
  let video!: HTMLVideoElement;
  const sync = () => setPosition(Math.round(video.currentTime * 1000));
  let pending: number | undefined;
  const stop = () => {
    if (pending !== undefined) video.cancelVideoFrameCallback(pending);
    pending = undefined;
  };
  const watch = () => {
    pending = video.requestVideoFrameCallback((_, frame) => {
      setPosition(Math.round(frame.mediaTime * 1000));
      watch();
    });
  };
  const toggle = (open: boolean) => {
    stop();
    setInspect(open);
    if (open) {
      sync();
      if (typeof video.requestVideoFrameCallback === 'function') watch();
    }
  };
  onCleanup(stop);
  const fail = () => { if (!request.signal.aborted) setFailed(true); };
  const title = () => props.item.start ? formatLocalDateTime(props.item.start) : props.t.segment(props.item.index + 1);
  onCleanup(() => request.abort());
  onSettled(() => {
    void getSources(props.item.segment, request.signal).then(sources => {
      if (request.signal.aborted) return;
      if (sources.files.some(entry => entry.kind === 'rlog' || entry.kind === 'qlog')) setLogs(sources);
      return attachVideo(video, sources, request.signal);
    }).catch(fail);
  });
  return (
    <Dialog open wide class="device-logs__player" title={title()} closeLabel={props.t.close} onClose={props.close}>
      <div class="device-logs__stage">
        <video ref={video} controls playsinline autoplay aria-label={title()} hidden={failed()}
          onTimeUpdate={() => { if (inspect() && pending === undefined) sync(); }} onSeeked={sync} onLoadedMetadata={() => setReady(true)} onError={fail} />
        <Show when={!ready() || failed()}>
          <span role="status">{failed() ? props.t.videoError : <><Spinner />{props.t.loading}</>}</span>
        </Show>
      </div>
      <Show when={logs()}>{sources =>
        <details onToggle={event => toggle(event.currentTarget.open)}>
          <DisclosureRow label={props.t.info} />
          <Show when={inspect()}>
            <SegmentInfo sources={sources()} t={props.t} position={position()} />
          </Show>
        </details>
      }</Show>
    </Dialog>
  );
}
