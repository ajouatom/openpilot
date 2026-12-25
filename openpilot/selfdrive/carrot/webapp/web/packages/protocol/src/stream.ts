import { count, object, text } from './guards.ts';
import { readJobs } from './jobs.ts';
import { protocolVersion } from './schema.ts';
import type { JobSnapshot, StateSample, StateTopic, StreamFrame } from './index.ts';

export type StreamTopic = StateTopic | 'jobs';
const allTopics: readonly StreamTopic[] = [
  'carState', 'controlsState', 'deviceState', 'obdData', 'roadCameraState', 'liveCalibration',
  'uiDebug', 'selfdriveState', 'carrotMan', 'modelV2', 'radarState', 'carControl', 'longitudinalPlan',
  'accelerometer', 'jobs',
];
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
  /** Also null if a newer job kind or status makes the full history unreadable. */
  jobs: JobSnapshot | null;
}

function hello(frame: Record<string, unknown>): frame is Hello {
  return frame.kind === 'hello' && frame.protocol_version === protocolVersion && text(frame.stream_epoch)
    && text(frame.server_build_id) && Array.isArray(frame.supported_features) && frame.supported_features.every(text);
}

const sensor = (value: unknown) => value === null || Number.isFinite(value);
const gears = new Set(['park', 'drive', 'neutral', 'reverse', 'sport', 'low', 'brake', 'eco', 'manumatic']);

const frameTime = (value: unknown): value is string => typeof value === 'string' && /^[1-9]\d{0,19}$/.test(value);
const angle = (value: unknown) => typeof value === 'number' && Number.isFinite(Math.fround(value));

const optional = (value: unknown) => value === undefined || sensor(value);
const light = (value: unknown) => value === undefined || value === 0 || value === 1 || value === 2;
const finite = (value: unknown) => typeof value === 'number' && Number.isFinite(value);
const finites = (value: unknown, length?: number): value is number[] => Array.isArray(value)
  && (length === undefined ? value.length <= 40 : value.length === length) && value.every(finite);

function cluster(value: unknown) {
  return object(value) && [value.speedMps, value.setSpeedKph, value.gearStep, value.fuel, value.urea].every(sensor)
    && [value.leftBlinker, value.rightBlinker, value.leftBlindspot, value.rightBlindspot, value.brakeLights,
      value.laneMode, value.evActive].every(v => typeof v === 'boolean')
    && finite(value.leftLaneLine) && finite(value.rightLaneLine)
    && Array.isArray(value.tiresPsi) && value.tiresPsi.length === 4 && value.tiresPsi.every(sensor);
}

// Three equally long coordinate lists. A partial line would draw a false road.
const roadLine = (value: unknown) => object(value) && finites(value.x)
  && finites(value.y, value.x.length) && finites(value.z, value.x.length);
const roadLines = (lines: unknown, scores: unknown, limit: number) => Array.isArray(lines) && lines.length <= limit
  && lines.every(roadLine) && finites(scores, lines.length);
const radarTrack = (value: unknown) => object(value) && [value.dRel, value.yRel, value.vLead, value.vLat].every(finite)
  && typeof value.radar === 'boolean' && Number.isInteger(value.trackId);

function reading(topic: string, p: unknown, sourceNs: string): boolean {
  if (!object(p)) return false;
  switch (topic) {
    case 'carState':
      // Older hosts publish vEgo only. Unknown gears and unavailable sensors are null.
      return sensor(p.vEgo) && (p.aEgo === undefined || sensor(p.aEgo))
        && (p.steeringAngleDeg === undefined || sensor(p.steeringAngleDeg))
        && (p.gearShifter == null || (typeof p.gearShifter === 'string' && gears.has(p.gearShifter)))
        && (p.cruiseSpeedMps == null || (typeof p.cruiseSpeedMps === 'number'
          && Number.isFinite(p.cruiseSpeedMps) && p.cruiseSpeedMps >= 0))
        && (p.cluster == null || cluster(p.cluster));
    case 'controlsState':
      return sensor(p.curvature) && optional(p.lateralOutput)
        && (p.activeLaneLine == null || typeof p.activeLaneLine === 'boolean');
    case 'modelV2':
      return count(p.frameId) && p.frameId <= 0xffff_ffff && roadLine(p.path)
        && roadLines(p.laneLines, p.laneLineProbs, 4) && roadLines(p.roadEdges, p.roadEdgeStds, 2)
        && (p.lead === null || (object(p.lead) && finite(p.lead.prob) && finite(p.lead.x)));
    case 'radarState':
      return [p.leadOne, p.leadTwo].every(lead => lead === null || radarTrack(lead))
        && Array.isArray(p.tracks) && p.tracks.length <= 24 && p.tracks.every(radarTrack);
    case 'carControl': return typeof p.latActive === 'boolean' && typeof p.longActive === 'boolean';
    case 'longitudinalPlan': return sensor(p.drivingMode) && light(p.trafficLight) && sensor(p.cruiseTargetKph);
    case 'uiDebug': return typeof p.recording === 'boolean';
    case 'selfdriveState':
      return count(p.alert) && p.alert <= 0xffff && typeof p.enabled === 'boolean'
        && count(p.promptSequence) && p.promptSequence <= 0xffff_ffff && optional(p.gap);
    case 'carrotMan':
      return typeof p.countdown === 'number' && Number.isInteger(p.countdown)
        && p.countdown >= -0x8000_0000 && p.countdown <= 0x7fff_ffff
        && optional(p.speedLimitKph) && optional(p.desiredSpeedKph) && light(p.trafficLight)
        && (p.desiredSource == null || typeof p.desiredSource === 'string');
    case 'roadCameraState':
      return count(p.frameId) && p.frameId <= 0xffff_ffff
        && frameTime(p.timestampSof) && frameTime(p.timestampEof)
        && BigInt(p.timestampSof) <= BigInt(p.timestampEof) && BigInt(p.timestampEof) <= BigInt(sourceNs)
        && (p.sensor == null || typeof p.sensor === 'string');
    case 'liveCalibration':
      return typeof p.calibrated === 'boolean' && Array.isArray(p.rpyCalib) && p.rpyCalib.length === 3
        && p.rpyCalib.every(angle) && (p.outOfRange === undefined || typeof p.outOfRange === 'boolean');
    case 'accelerometer': return finites(p.acceleration, 3) && finite(p.shake);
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
    && (value.warning_until_age_ms == null || (
      value.topic === 'selfdriveState' && value.valid && value.stale && value.age_ms > value.ttl_ms
      && count(value.warning_until_age_ms) && value.warning_until_age_ms > value.age_ms
      && value.warning_until_age_ms - value.age_ms <= 10_000))
    && (value.valid && !value.stale
      ? reading(value.topic, value.payload, value.source_monotonic_time) : value.payload === null);
}

// Server clock origins are unrelated to performance.now(). Only advance the reported age by local elapsed time.
function expiresAt(state: StreamState, item: StateSample) {
  const deadline = item.stale ? item.warning_until_age_ms ?? Infinity : item.ttl_ms;
  return state.receivedAtMs + (deadline - item.age_ms);
}

export function expireStream(state: StreamState, nowMs: number): StreamState {
  let states = state.states;
  for (const item of Object.values(states)) {
    if (nowMs >= expiresAt(state, item)) {
      // Only the host can start a loss warning. Local time can only end it.
      const expired = { ...item, stale: true, payload: null };
      delete expired.warning_until_age_ms;
      states = { ...states, [item.topic]: expired };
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
  if (frame.kind === 'hello') {
    if (!hello(frame) || (previous && frame.server_build_id !== previous.hello.server_build_id)) return null;
    return pending(frame);
  }
  if (!previous || frame.stream_epoch !== previous.hello.stream_epoch) return null;
  const subscribed = (topic: StreamTopic) => topics.includes(topic) && previous.hello.supported_features.includes(topic);

  if (frame.kind === 'gap') {
    return previous.seq !== null && frame.cursor === previous.cursor ? pending(previous.hello, previous.cursor) : null;
  }
  if (frame.kind === 'event') {
    if (previous.seq === null || !text(frame.topic) || !count(frame.cursor)
      || frame.cursor !== previous.cursor + 1 || frame.event_id !== `${frame.stream_epoch}:${frame.cursor}`) return null;
    // Future event topics share the ordered cursor but cannot replace known history.
    if (frame.topic === 'jobs' && !subscribed('jobs')) return null;
    const jobs = frame.topic === 'jobs' ? readJobs(frame.payload) : previous.jobs;
    return jobs === undefined ? null : { ...expireStream(previous, nowMs), cursor: frame.cursor, jobs };
  }

  let { cursor, jobs: history } = previous;
  if (frame.kind === 'snapshot') {
    if (previous.seq !== null || frame.seq !== 0 || !count(frame.cursor) || frame.cursor < cursor) return null;
    if ((frame.jobs !== null) !== subscribed('jobs')) return null;
    const jobs = frame.jobs === null ? null : readJobs(frame.jobs);
    if (jobs === undefined) return null;
    cursor = frame.cursor;
    history = jobs;
  } else if (frame.kind === 'state') {
    if (previous.seq === null || frame.seq !== previous.seq + 1) return null;
  } else {
    // Ignore unordered extensions only after handshake. Never skip a sequence number.
    return previous.seq !== null && text(frame.kind) && !('seq' in frame) && !('cursor' in frame)
      ? expireStream(previous, nowMs) : null;
  }

  const states: StreamState['states'] = {};
  if (!count(frame.seq) || !Array.isArray(frame.states) || frame.states.length > allTopics.length - 1) return null;
  for (const item of frame.states) {
    if (!sample(item) || !subscribed(item.topic) || states[item.topic]) return null;
    const last = previous.states[item.topic];
    const source = BigInt(item.source_monotonic_time);
    if (source > 0xffff_ffff_ffff_ffffn) return null;
    states[item.topic] = item;
    if (!last) continue;
    const priorSource = BigInt(last.source_monotonic_time);
    if (source < priorSource || item.received_monotonic_ms < last.received_monotonic_ms) return null;
    if (source !== priorSource) continue;
    // A full state can repeat a slow topic. Queued frames must never revive it.
    if (item.received_monotonic_ms !== last.received_monotonic_ms || item.ttl_ms !== last.ttl_ms) return null;
    if (last.warning_until_age_ms != null && item.warning_until_age_ms != null
      && last.warning_until_age_ms !== item.warning_until_age_ms) return null;
    const elapsed = Math.floor(nowMs) - Math.floor(previous.receivedAtMs);
    const age_ms = Math.max(item.age_ms, last.age_ms + elapsed);
    states[item.topic] = last.stale ? { ...item, age_ms, stale: true, payload: null } : { ...item, age_ms };
  }
  return expireStream({ hello: previous.hello, seq: frame.seq, states, receivedAtMs: nowMs, cursor, jobs: history }, nowMs);
}

/** One same-origin subscription. A document pauses while hidden. A worker owner can dispose and restart it. */
export function connectStream(onUpdate: (state: StreamState | null) => void,
  topics: readonly StreamTopic[] = allTopics, expectedBuildId?: string) {
  const requested = [...new Set(topics)];
  if (!requested.length || requested.some(t => !allTopics.includes(t))) throw new RangeError('Invalid stream topics');
  const url = new URL('/api/v1/stream', location.origin);
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
  url.search = '?topics=' + requested.join(',');

  let current: WebSocket | null = null;
  let buildId = expectedBuildId;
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
        next = Math.min(next, expiresAt(state, item));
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
    let socket: WebSocket;
    try { socket = current = new WebSocket(url); } catch {
      // A browser policy may reject construction before any socket events exist.
      stop();
      return onUpdate(null);
    }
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
      // A stale page cannot fix an incompatible server by reopening its socket.
      if (frame?.kind === 'hello' && (frame.protocol_version !== protocolVersion
        || !text(frame.server_build_id) || (buildId !== undefined && frame.server_build_id !== buildId))) {
        stop();
        return onUpdate(null);
      }
      state = reduceStream(state, frame, performance.now(), requested);
      if (!state) return reconnect();
      buildId ??= state.hello.server_build_id;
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
  function stop() {
    globalThis.document?.removeEventListener('visibilitychange', visibility);
    reset();
  }
  globalThis.document?.addEventListener('visibilitychange', visibility);
  connect();
  return stop;
}
