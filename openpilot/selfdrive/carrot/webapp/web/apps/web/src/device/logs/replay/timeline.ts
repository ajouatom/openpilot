import { FramedLog, type LogEvent } from './framing.ts';

export type { LogEvent } from './framing.ts';
export type TimelineFrame = {
  frameId: number;
  segmentNum: number;
  segmentId: number;
  logMonoTime: string;
  timestampSof: string;
  timestampEof: string;
  timeMs: number;
};

export type Timeline = {
  eventCount: number;
  originNs: string;
  syncMode: 'camera-frame' | 'log-time';
  durationMs: number;
  frames: TimelineFrame[];
};

// Event.schema.fields[name].proto.discriminantValue in openpilot/cereal/log.capnp.
// These are union tags, not field ordinals. Only replay display services can
// anchor the log clock (initData can come from much earlier in the route).
export const services = {
  roadCameraState: 1, deviceState: 5, controlsState: 6, radarState: 12,
  liveCalibration: 18, carState: 21, carControl: 22, longitudinalPlan: 23,
  gpsLocationExternal: 47, liveParameters: 60, cameraOdometry: 62, lateralPlan: 63,
  modelV2: 73, peripheralState: 78, liveTorqueParameters: 92, carrotMan: 105,
  carrotNavi: 106, livePose: 127, selfdriveState: 128, liveDelay: 144,
};
const display = new Set(Object.values(services));
const hud = new Set([
  services.carState, services.controlsState, services.deviceState, services.peripheralState,
  services.carrotMan, services.selfdriveState, services.gpsLocationExternal, services.longitudinalPlan,
]);
const qRoadEncodeIdx = 88;
const maxDurationMs = 180_000;
const maxDurationNs = BigInt(maxDurationMs) * 1_000_000n;
const maxFrames = 16_384;

type Index = {
  frameId: number;
  segmentId: number;
  segmentNum: number;
  logMonoTime: bigint;
  timestampSof: bigint;
  timestampEof: bigint;
};

function readIndex(data: DataView, logMonoTime: bigint): Index {
  // EncodeIndex.schema slot offsets, converted to bytes. Older encoders may
  // omit the optional clocks after segmentId and segmentIdEncode.
  if (data.byteLength < 24) throw new Error('Incomplete camera index');
  return {
    frameId: data.getUint32(0, true),
    segmentNum: data.getInt32(12, true),
    segmentId: data.getUint32(16, true),
    timestampSof: data.byteLength >= 32 ? data.getBigUint64(24, true) : 0n,
    timestampEof: data.byteLength >= 40 ? data.getBigUint64(32, true) : 0n,
    logMonoTime,
  };
}

function elapsed(time: bigint, origin: bigint) {
  if (!origin || time < origin || time - origin > maxDurationNs) return undefined;
  return Math.round(Number(time - origin) / 1e6);
}

function cameraFrames(indexes: Index[], segmentIndex: number): TimelineFrame[] {
  const matching = indexes.filter(i => i.segmentNum === segmentIndex);
  const ordered = (matching.length ? matching : indexes).sort((a, b) =>
    a.segmentId - b.segmentId || Number(a.logMonoTime - b.logMonoTime));
  const base = ordered[0];
  const frames: TimelineFrame[] = [];
  for (const item of ordered) {
    // loggerd/loggerd.cc passes timestampEof / 1000 to VideoWriter for PTS.
    // Keep each fallback relative to its own first frame, never mix origins.
    const timeMs = elapsed(item.timestampEof, base.timestampEof)
      ?? elapsed(item.timestampSof, base.timestampSof)
      ?? elapsed(item.logMonoTime, base.logMonoTime);
    if (timeMs === undefined) continue;
    frames.push({
      ...item, timeMs, logMonoTime: String(item.logMonoTime),
      timestampSof: String(item.timestampSof), timestampEof: String(item.timestampEof),
    });
  }
  // A missing camera timestamp can introduce a local inversion in mixed clocks.
  return frames.sort((a, b) => a.timeMs - b.timeMs);
}

/** Return the last frame presented by this playhead, including ties and backward seeks. */
export function frameAt(timeline: Timeline, timeMs: number): TimelineFrame | undefined {
  return latestAt(timeline.frames, timeMs);
}

/** Never look ahead to a later observation, including after a backward seek. */
export function latestAt<T extends { timeMs: number }>(frames: readonly T[], timeMs: number): T | undefined {
  if (!Number.isFinite(timeMs)) return undefined;
  let low = 0;
  let high = frames.length;
  while (low < high) {
    const mid = (low + high) >>> 1;
    if (frames[mid].timeMs <= timeMs) low = mid + 1;
    else high = mid;
  }
  return frames[low - 1];
}

/** Pass frameId only for modelV2 and roadCameraState. Other services follow logMonoTime. */
export function createEventClock(timeline: Pick<Timeline, 'originNs' | 'frames'>) {
  const origin = BigInt(timeline.originNs);
  const times = new Map(timeline.frames.map(frame => [frame.frameId, frame.timeMs]));
  return (logMonoTime: bigint, frameId?: number): number => {
    const aligned = frameId === undefined ? undefined : times.get(frameId);
    return aligned ?? Math.max(0, Math.min(maxDurationMs, Math.round(Number(logMonoTime - origin) / 1e6)));
  };
}

export class TimelineBuilder {
  private readonly segmentIndex: number;
  private readonly onEvent?: (event: LogEvent) => void;
  private readonly log = new FramedLog();
  private readonly indexes: Index[] = [];
  private readonly frameEvents = new Map<number, bigint>();
  private eventCount = 0;
  private first = 0n;
  private firstHud = 0n;
  private last = 0n;

  constructor(segmentIndex: number, onEvent?: (event: LogEvent) => void) {
    if (!Number.isSafeInteger(segmentIndex) || segmentIndex < 0) throw new Error('Invalid segment number');
    this.segmentIndex = segmentIndex;
    this.onEvent = onEvent;
  }

  push(chunk: Uint8Array) {
    this.log.push(chunk, event => {
      this.eventCount++;
      this.ingest(event);
      this.onEvent?.(event);
    });
  }

  private ingest({ discriminant: tag, logMonoTime: time, valid, payload }: LogEvent) {
    if (!time || (tag !== qRoadEncodeIdx && !display.has(tag))) return;
    const data = payload()?.data;
    if (!data?.byteLength) throw new Error('Missing log payload');
    if (tag === qRoadEncodeIdx) {
      if (this.indexes.length >= maxFrames) throw new Error('Too many camera indexes');
      this.indexes.push(readIndex(data, time));
      return;
    }
    if (valid) {
      if (!this.first || time < this.first) this.first = time;
    } else {
      // Legacy HUD sources sometimes provide values with a failed health bit.
      if (!hud.has(tag)) return;
      if (!this.firstHud || time < this.firstHud) this.firstHud = time;
    }
    if (tag === services.modelV2 || tag === services.roadCameraState) {
      const id = data.getUint32(0, true);
      if (time > (this.frameEvents.get(id) ?? 0n)) this.frameEvents.set(id, time);
      if (this.frameEvents.size > maxFrames) throw new Error('Too many camera events');
    } else if (time > this.last) this.last = time;
  }

  finish(): Timeline {
    this.log.finish();
    const frames = cameraFrames(this.indexes, this.segmentIndex);
    const origin = frames.length ? BigInt(frames[0].logMonoTime) : this.first || this.firstHud;
    if (!origin) throw new Error('No replay display events');
    const originNs = String(origin);
    const clock = createEventClock({ originNs, frames });
    let durationMs = Math.max(frames.at(-1)?.timeMs ?? 0, clock(this.last));
    for (const [id, time] of this.frameEvents) durationMs = Math.max(durationMs, clock(time, id));
    return {
      eventCount: this.eventCount, originNs, durationMs, frames,
      syncMode: frames.length ? 'camera-frame' : 'log-time',
    };
  }
}
