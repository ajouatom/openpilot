import type { StateSample, StreamState } from '@carrot/protocol';
import type { Model } from './overlay/projection';

type Snapshot = StreamState['states'];
type Exposure = { eof: bigint; expires: number; sensor?: string | null };
type Matched = (typeof matched)[number];
type Current = (typeof current)[number];
export type Readings = { [topic in Matched | Current]?: StateSample } & {
  expires: number;
  /** The road seen in this exposure, or in one of the two before it. */
  model?: Model;
  rpy: readonly number[];
  sensor?: string | null;
};

// Fast signals must belong to the frame on screen. The others change slowly
// enough that the latest live reading is the right one.
const matched = ['carState', 'controlsState', 'radarState', 'carControl'] as const;
const current = ['selfdriveState', 'carrotMan', 'longitudinalPlan', 'deviceState'] as const;
const toleranceMs = 150;
// The stream sends only the latest reading each 50 ms, so it can skip a camera
// or model frame. A neighbour this close still describes the same road.
const neighbours = [0, 1, 2];
// The frame ID travels beside the video and can arrive just after its picture.
// Keep the previous match for that moment so the road does not blink.
const lateMs = 150;
// More than the camera's 500 ms lifetime at 20 Hz. Keep both maps bounded
// even if only the data channel survives or a sender repeats its frame IDs.
const capacity = 32;
const nsPerMs = 1_000_000n;

export function fresh(sample?: StateSample) {
  return sample?.valid && !sample.stale && sample.age_ms < sample.ttl_ms ? sample.payload : undefined;
}

// These arrive every 10 ms and live for 100 ms, so one late packet empties a panel of numbers.
const brief = ['carState', 'controlsState', 'carControl'] as const;
export const holdMs = 250;

/** Keep the last fast readings for a moment. For figures only, never for what is drawn on the road. */
export function createHold() {
  const last = new Map<Matched, { sample: StateSample; at: number }>();
  return (readings: Readings | undefined, now: number) => {
    const next: { [topic in Matched | Current]?: StateSample } = { ...readings };
    for (const topic of brief) {
      const sample = next[topic];
      const held = last.get(topic);
      if (sample) last.set(topic, { sample, at: now });
      else if (held && now < held.at + holdMs) next[topic] = held.sample;
      else last.delete(topic);
    }
    return next;
  };
}

function recent<T>(map: Map<number, T>, id: number) {
  const back = neighbours.find(step => map.has(id - step));
  return back === undefined ? undefined : map.get(id - back);
}

function remember<T>(map: Map<number, T>, id: number, value: T) {
  map.delete(id);
  map.set(id, value);
  if (map.size > capacity) map.delete(map.keys().next().value!);
}

// The data channel, the compositor and the sensor socket are unordered.
// Use exact frame identities. Never compare a browser clock to a boot timestamp.
export function createFrameSync() {
  const mappings = new Map<number, number>();
  const exposures = new Map<number, Exposure>();
  const models = new Map<number, Model>();
  const observations: Snapshot[] = [];
  let presented: number | undefined;
  let shown: { id: number; at: number } | undefined;
  let epoch: string | undefined;
  let last: StreamState | undefined;

  function reset() {
    mappings.clear();
    exposures.clear();
    models.clear();
    observations.length = 0;
    presented = undefined;
    shown = undefined;
    epoch = undefined;
    last = undefined;
  }

  function receive(state: StreamState | undefined | null) {
    if (!state || state.seq === null) return reset();
    if (epoch !== undefined && (epoch !== state.hello.stream_epoch || (last && state.seq < last.seq!))) reset();
    epoch = state.hello.stream_epoch;
    const { roadCameraState: camera, liveCalibration, modelV2 } = state.states;
    const road = fresh(camera);
    const calibration = fresh(liveCalibration);
    if (!camera || !road || !('timestampEof' in road) || !calibration
      || !('calibrated' in calibration) || !calibration.calibrated) {
      reset();
      return;
    }
    const eof = BigInt(road.timestampEof);
    const ageAtSource = BigInt(camera.source_monotonic_time) - eof;
    const expires = state.receivedAtMs + camera.ttl_ms - camera.age_ms - Number(ageAtSource) / 1e6;
    remember(exposures, road.frameId, { eof, expires, sensor: road.sensor });
    const model = fresh(modelV2);
    if (model && 'laneLines' in model) remember(models, model.frameId, model);
    else models.clear();
    // Local expiry does not increment the server sequence. Preserve that gap
    // so later readings cannot bring a retired sample back onto a frozen frame.
    if (state.seq !== last?.seq || matched.some(topic => !fresh(state.states[topic]) && fresh(last?.states[topic]))) {
      observations.push(state.states);
      if (observations.length > capacity) observations.shift();
    }
    last = state;
  }

  /** Nothing for a reading that is missing or has outlived its source since it arrived. */
  function live(topic: keyof Snapshot, now: number) {
    const sample = last?.states[topic];
    return sample && fresh(sample) && now < last!.receivedAtMs + sample.ttl_ms - sample.age_ms ? sample : undefined;
  }

  // A sample belongs to an exposure only within that signal's own time
  // tolerance. Loss of its live source immediately invalidates the history.
  function nearest(topic: Matched, eof: bigint, now: number) {
    const latest = live(topic, now);
    if (!latest) return;
    let best: StateSample | undefined;
    let distance = BigInt(Math.min(latest.ttl_ms, toleranceMs)) * nsPerMs;
    for (let i = observations.length - 1; i >= 0; i--) {
      const sample = observations[i][topic];
      if (!sample || !fresh(sample)) break;
      const delta = BigInt(sample.source_monotonic_time) - eof;
      const magnitude = delta < 0n ? -delta : delta;
      if (magnitude < distance) {
        best = sample;
        distance = magnitude;
      }
      if (delta <= 0n) break;
    }
    return best;
  }

  function match(now: number): Readings | undefined {
    const known = presented === undefined ? undefined : mappings.get(presented);
    if (known !== undefined) shown = { id: known, at: now };
    else if (presented === undefined || (shown && now >= shown.at + lateMs)) shown = undefined;
    const id = shown?.id;
    const exposure = id === undefined ? undefined : recent(exposures, id);
    const calibration = fresh(live('liveCalibration', now));
    if (id === undefined || !exposure || now >= exposure.expires || !calibration || !('rpyCalib' in calibration)) return;
    const model = live('modelV2', now) && recent(models, id);
    const readings: Readings = {
      expires: known === undefined ? Math.min(exposure.expires, shown!.at + lateMs) : exposure.expires, model, rpy: calibration.rpyCalib, sensor: exposure.sensor,
    };
    for (const topic of matched) readings[topic] = nearest(topic, exposure.eof, now);
    if (!readings.carState && !readings.controlsState && !model) return;
    for (const topic of current) readings[topic] = live(topic, now);
    return readings;
  }

  return {
    reset, receive, match,
    mapping: (id: number, rtp: number) => remember(mappings, rtp, id),
    frame: (rtp: number | undefined) => { presented = rtp; },
  };
}
