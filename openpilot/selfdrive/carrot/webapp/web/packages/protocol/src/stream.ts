import { protocolVersion } from './schema.ts';
import type { JobSnapshot, StateSample, StateTopic, StreamFrame } from './index.ts';

export type StreamTopic = StateTopic | 'jobs';
const allTopics: readonly StreamTopic[] = ['carState', 'controlsState', 'deviceState', 'obdData', 'jobs'];
const maxBytes = 32 * 1024;
const silenceMs = 45_000; // Three missed 15 s heartbeats.
type Hello = Extract<StreamFrame, { kind: 'hello' }>;

export interface StreamState {
  hello: Hello;
  /** Null until the full snapshot arrives, including after a gap. */
  seq: number | null;
  states: Partial<Record<StateTopic, StateSample>>;
  receivedAtMs: number;
  cursor: number;
  jobs: JobSnapshot | null;
}

function object(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === 'object' && !Array.isArray(value);
}

function text(value: unknown): value is string {
  return typeof value === 'string' && !!value.trim();
}

function count(value: unknown): value is number {
  return typeof value === 'number' && Number.isSafeInteger(value) && value >= 0;
}

function hello(frame: Record<string, unknown>): frame is Hello {
  return frame.kind === 'hello' && frame.protocol_version === protocolVersion && text(frame.stream_epoch)
    && text(frame.server_build_id) && Array.isArray(frame.supported_features) && frame.supported_features.every(text);
}

function jobs(value: unknown): value is JobSnapshot {
  return object(value) && Array.isArray(value.jobs) && value.jobs.every(job =>
    object(job) && text(job.job_id) && text(job.request_id) && typeof job.cancelable === 'boolean'
    && (job.kind === 'diagnostics' || job.kind === 'log_upload' || job.kind === 'git_update')
    && text(job.status) && ['queued', 'running', 'cancel_requested', 'cancel_refused', 'succeeded', 'partial_failure',
      'failed', 'canceled', 'interrupted'].includes(job.status)
    && count(job.total) && count(job.failed) && count(job.succeeded) && count(job.created_at_ms) && count(job.updated_at_ms));
}

const sensor = (value: unknown) => value === null || Number.isFinite(value);

function reading(topic: string, p: unknown): boolean {
  if (!object(p)) return false;
  switch (topic) {
    case 'carState': return sensor(p.vEgo);
    case 'controlsState': return sensor(p.curvature);
    case 'deviceState':
      return sensor(p.memoryUsagePercent) && sensor(p.freeSpacePercent) && Array.isArray(p.cpuTempC)
        && p.cpuTempC.every(sensor) && typeof p.deviceType === 'string' && typeof p.started === 'boolean';
    case 'obdData':
      return typeof p.connected === 'boolean' && Array.isArray(p.tires)
        && p.tires.every(tire => object(tire) && sensor(tire.pressurePsi) && sensor(tire.temperatureC))
        && [p.battTempMax, p.packVoltage, p.packPower, p.availDischargePower, p.availChargePower].every(sensor);
    default: return false;
  }
}

function sample(value: unknown): value is StateSample {
  return object(value) && text(value.topic) && value.topic !== 'jobs' && allTopics.some(t => t === value.topic)
    && typeof value.source_monotonic_time === 'string' && /^\d{1,20}$/.test(value.source_monotonic_time)
    && count(value.received_monotonic_ms) && count(value.age_ms) && count(value.ttl_ms) && value.ttl_ms > 0
    && typeof value.valid === 'boolean' && typeof value.stale === 'boolean'
    && (value.valid && !value.stale ? reading(value.topic, value.payload) : value.payload === null);
}

// Server clock origins are unrelated to performance.now(). Only advance the reported age by local elapsed time.
function expiresAt(state: StreamState, item: StateSample) {
  return state.receivedAtMs + (item.ttl_ms - item.age_ms);
}

export function expireStream(state: StreamState, nowMs: number): StreamState {
  let states = state.states;
  for (const item of Object.values(states)) {
    if (!item.stale && nowMs >= expiresAt(state, item)) {
      states = { ...states, [item.topic]: { ...item, stale: true, payload: null } };
    }
  }
  return states === state.states ? state : { ...state, states };
}

function pending(hello: Hello, cursor = 0): StreamState {
  return { hello, seq: null, states: {}, receivedAtMs: 0, cursor, jobs: null };
}

/** Null invalidates the connection. Resume only with a new hello and snapshot. */
export function reduceStream(previous: StreamState | null, frame: unknown, nowMs: number,
  topics: readonly StreamTopic[] = allTopics): StreamState | null {
  if (!object(frame)) return null;
  if (hello(frame)) return pending(frame);
  if (!previous || frame.stream_epoch !== previous.hello.stream_epoch) return null;
  const subscribed = (topic: StreamTopic) => topics.includes(topic) && previous.hello.supported_features.includes(topic);

  if (frame.kind === 'gap') {
    return previous.seq !== null && frame.cursor === previous.cursor ? pending(previous.hello, previous.cursor) : null;
  }
  if (frame.kind === 'event') {
    if (previous.seq === null || frame.topic !== 'jobs' || !subscribed('jobs') || !count(frame.cursor)
      || frame.cursor !== previous.cursor + 1 || frame.event_id !== `${frame.stream_epoch}:${frame.cursor}`
      || !jobs(frame.payload)) return null;
    return { ...expireStream(previous, nowMs), cursor: frame.cursor, jobs: frame.payload };
  }

  let { cursor, jobs: history } = previous;
  if (frame.kind === 'snapshot') {
    if (previous.seq !== null || frame.seq !== 0 || !count(frame.cursor) || frame.cursor < cursor) return null;
    if (frame.jobs !== null && !jobs(frame.jobs)) return null;
    if ((frame.jobs !== null) !== subscribed('jobs')) return null;
    cursor = frame.cursor;
    history = frame.jobs;
  } else if (frame.kind !== 'state' || previous.seq === null || frame.seq !== previous.seq + 1) return null;

  const states: StreamState['states'] = {};
  if (!count(frame.seq) || !Array.isArray(frame.states) || frame.states.length > allTopics.length - 1) return null;
  for (const item of frame.states) {
    if (!sample(item) || !subscribed(item.topic) || states[item.topic]) return null;
    states[item.topic] = item;
  }
  return expireStream({ hello: previous.hello, seq: frame.seq, states, receivedAtMs: nowMs, cursor, jobs: history }, nowMs);
}

/** One same-origin subscription. A document pauses while hidden. A worker owner can dispose and restart it. */
export function connectStream(onUpdate: (state: StreamState | null) => void, topics: readonly StreamTopic[] = allTopics) {
  const requested = [...new Set(topics)];
  if (!requested.length || requested.some(t => !allTopics.includes(t))) throw new RangeError('Invalid stream topics');
  const url = new URL('/api/v1/stream', location.origin);
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
  url.search = '?topics=' + requested.join(',');

  let current: WebSocket | null = null;
  let state: StreamState | null = null;
  let retryMs = 500;
  let timer: ReturnType<typeof setTimeout>, expiry: ReturnType<typeof setTimeout>;
  let animation: number | undefined;

  function cancelPublish() {
    if (animation !== undefined) cancelAnimationFrame(animation);
    animation = undefined;
    clearTimeout(expiry);
  }

  function publish() {
    cancelPublish();
    if (state) {
      const now = performance.now();
      state = expireStream(state, now);
      let next = Infinity;
      for (const item of Object.values(state.states)) {
        if (!item.stale) next = Math.min(next, expiresAt(state, item));
      }
      if (Number.isFinite(next)) expiry = setTimeout(publish, Math.min(2_147_483_647, Math.ceil(next - now)));
    }
    onUpdate(state);
  }

  function reset() {
    cancelPublish();
    clearTimeout(timer);
    const socket = current;
    current = null;
    socket?.close();
    state = null;
  }

  function connect() {
    if (current || globalThis.document?.hidden) return;
    const socket = current = new WebSocket(url);
    function reconnect() {
      if (socket !== current) return;
      reset();
      timer = setTimeout(connect, retryMs);
      retryMs = Math.min(15_000, retryMs * 2);
      onUpdate(null);
    }
    timer = setTimeout(reconnect, silenceMs);
    socket.onclose = socket.onerror = reconnect;
    socket.onmessage = ({ data }) => {
      if (socket !== current) return;
      if (typeof data !== 'string' || data.length > maxBytes
        || (data.length * 3 > maxBytes && new TextEncoder().encode(data).length > maxBytes)) return reconnect();
      let frame;
      try { frame = JSON.parse(data); } catch { return reconnect(); }
      state = reduceStream(state, frame, performance.now(), requested);
      if (!state) return reconnect();
      clearTimeout(timer);
      timer = setTimeout(reconnect, silenceMs);
      if (state.seq !== null) retryMs = 500;
      // Coalesce only latest-state notifications. Preserve each ordered job event.
      if (frame.kind === 'state' && typeof requestAnimationFrame === 'function') {
        animation ??= requestAnimationFrame(publish);
      } else publish();
    };
  }

  function visibility() {
    if (!document.hidden) return connect();
    reset();
    onUpdate(null);
  }
  globalThis.document?.addEventListener('visibilitychange', visibility);
  connect();
  return () => {
    globalThis.document?.removeEventListener('visibilitychange', visibility);
    reset();
  };
}
