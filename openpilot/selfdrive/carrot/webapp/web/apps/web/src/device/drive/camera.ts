import { createEffect, createSignal, onCleanup, onSettled } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type CameraMetrics, type CameraReport, type CameraStatus, type Capabilities,
} from '@carrot/protocol';
import type { Road } from './road';

const path = '/api/v1/drive/diagnostics';
const phases: CameraStatus['phase'][] = ['idle', 'running', 'stopped', 'expired'];
const signals: CameraStatus['camera'][] = ['unavailable', 'waiting', 'invalid', 'stale', 'fresh'];
type Delivery = 'sending' | 'sent' | 'sendError' | 'sendUnknown' | 'reportExpired' | 'busy';

const count = (value: number) => Number.isSafeInteger(value) && value >= 0;
function validEvent(event: CameraStatus['events'][number]) {
  return phases.includes(event?.phase) && signals.includes(event.camera)
    && typeof event.signaling === 'boolean' && count(event.elapsed_s);
}

function validStatus(status: CameraStatus) {
  return validEvent(status) && Object.keys(status).length === 5
    && Array.isArray(status.events) && status.events.length <= 32
    && status.events.every(event => validEvent(event) && Object.keys(event).length === 4);
}

// The preview is also the exported data. Reject unexpected fields instead of
// previewing a filtered version that could differ from the server's copy.
function validReport(data: CameraReport) {
  const report = data?.report;
  const browser = report?.browser;
  return typeof data?.id === 'string' && /^[0-9a-f]{32}$/.test(data.id) && count(report?.captured_at_ms)
    && validStatus(report.status) && Object.keys(report).length === 3 && browser
    && Object.keys(browser).length === 4 && [browser.width, browser.height, browser.frames, browser.dropped].every(count);
}

function metrics(road: Road): CameraMetrics {
  const video = road.video;
  if (road.status() !== 'live') return { width: 0, height: 0, frames: 0, dropped: 0 };
  const quality = video.getVideoPlaybackQuality?.();
  return {
    width: video.videoWidth, height: video.videoHeight,
    frames: quality?.totalVideoFrames ?? 0, dropped: quality?.droppedVideoFrames ?? 0,
  };
}

export function createCameraDiagnostics(road: Road, features?: Capabilities) {
  const canControl = supportsFeature(features, 'control_camera_test');
  const canReport = supportsFeature(features, 'create_camera_report');
  const canSend = supportsFeature(features, 'send_camera_report');
  const [status, setStatus] = createSignal<CameraStatus>();
  const [video, setVideo] = createSignal(metrics(road));
  createEffect(road.status, () => { setVideo(metrics(road)); });
  const [failure, setFailure] = createSignal<'statusError' | 'controlError'>();
  const [pending, setPending] = createSignal<'start' | 'stop' | 'create' | 'send'>();
  const [report, setReport] = createSignal<CameraReport>();
  const [reportError, setReportError] = createSignal(false);
  const [delivery, setDelivery] = createSignal<Delivery>();
  const lifetime = new AbortController();
  const { signal } = lifetime;
  let read: AbortController | undefined;
  let timer: number | undefined;

  function update(next: CameraStatus) {
    if (!validStatus(next)) throw new HttpError('invalid');
    setStatus(next);
    setVideo(metrics(road));
    if (next.phase === 'running') timer = window.setTimeout(refresh, 2000);
  }

  async function refresh() {
    if (signal.aborted || read || pending() === 'start' || pending() === 'stop') return;
    clearTimeout(timer);
    setFailure(undefined);
    const request = new AbortController();
    read = request;
    try {
      const data = await apiJson('get', path, { signal: request.signal });
      if (!request.signal.aborted) update(data);
    } catch {
      if (!request.signal.aborted) {
        setStatus(undefined);
        setFailure('statusError');
      }
    } finally {
      if (read === request) read = undefined;
    }
  }

  async function control() {
    if (!canControl || pending() || !status()) return;
    const action = status()?.phase === 'running' ? 'stop' : 'start';
    clearTimeout(timer);
    read?.abort();
    read = undefined;
    setPending(action);
    try {
      const data = await apiJson('post', path, { signal, body: { action } });
      if (!signal.aborted) update(data);
    } catch {
      if (!signal.aborted) {
        setStatus(undefined);
        setFailure('controlError');
      }
    } finally {
      if (!signal.aborted) setPending(undefined);
    }
  }

  async function create() {
    if (!canReport || pending()) return;
    setPending('create');
    setReportError(false);
    setReport(undefined);
    setDelivery(undefined);
    const body = metrics(road);
    setVideo(body);
    try {
      const data = await apiJson('post', '/api/v1/drive/diagnostics/report', { signal, body });
      if (signal.aborted) return;
      if (!validReport(data)) throw new HttpError('invalid');
      setReport(data);
    } catch {
      if (!signal.aborted) setReportError(true);
    } finally {
      if (!signal.aborted) setPending(undefined);
    }
  }

  const sendable = () => canSend && !!report() && !pending() && delivery() !== 'sent' && delivery() !== 'reportExpired';
  async function send() {
    const current = report();
    if (!current || !sendable()) return;
    setPending('send');
    setDelivery('sending');
    try {
      const result = await apiJson('post', '/api/v1/drive/diagnostics/send', {
        signal, timeoutMs: 10_000, body: { id: current.id },
      });
      if (!signal.aborted) setDelivery(result?.sent === true ? 'sent' : 'sendUnknown');
    } catch (error) {
      if (signal.aborted) return;
      const code = error instanceof HttpError ? error.status : undefined;
      setDelivery(code === 404 ? 'reportExpired' : code === 409 ? 'busy'
        : code === 502 ? 'sendError' : 'sendUnknown');
    } finally {
      if (!signal.aborted) setPending(undefined);
    }
  }

  onSettled(() => { void refresh(); });
  onCleanup(() => {
    clearTimeout(timer);
    read?.abort();
    lifetime.abort();
  });
  return {
    canControl, canReport, canSend, status, video, pending, failure, refresh, control,
    report, reportError, create, sendable, send, delivery,
  };
}
