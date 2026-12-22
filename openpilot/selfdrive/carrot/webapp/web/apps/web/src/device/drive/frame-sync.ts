import type { StateSample, StreamState } from '@carrot/protocol';

type Snapshot = StreamState['states'];
type Exposure = { eof: bigint; expires: number };
// More than the camera's 500 ms lifetime at 20 Hz. Keep both maps bounded
// even if only the data channel survives or a sender repeats its frame IDs.
const capacity = 32;
const nsPerMs = 1_000_000n;

export function fresh(sample?: StateSample) {
  return sample?.valid && !sample.stale && sample.age_ms < sample.ttl_ms ? sample.payload : undefined;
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
  const observations: Snapshot[] = [];
  let presented: number | undefined;
  let epoch: string | undefined;
  let last: StreamState | undefined;

  function reset() {
    mappings.clear();
    exposures.clear();
    observations.length = 0;
    presented = undefined;
    epoch = undefined;
    last = undefined;
  }

  function receive(state: StreamState | undefined | null) {
    if (!state || state.seq === null) return reset();
    if (epoch !== undefined && (epoch !== state.hello.stream_epoch || (last && state.seq < last.seq!))) reset();
    epoch = state.hello.stream_epoch;
    const { roadCameraState: camera, liveCalibration, carState, controlsState } = state.states;
    const road = fresh(camera);
    const calibration = fresh(liveCalibration);
    if (!camera || !road || !('frameId' in road) || !calibration
      || !('calibrated' in calibration) || !calibration.calibrated) {
      reset();
      return;
    }
    const eof = BigInt(road.timestampEof);
    const ageAtSource = BigInt(camera.source_monotonic_time) - eof;
    const expires = state.receivedAtMs + camera.ttl_ms - camera.age_ms - Number(ageAtSource) / 1e6;
    remember(exposures, road.frameId, { eof, expires });
    // Local expiry does not increment the server sequence. Preserve that gap
    // so later readings cannot bring a retired sample back onto a frozen frame.
    if (state.seq !== last?.seq || (!fresh(carState) && fresh(last.states.carState))
      || (!fresh(controlsState) && fresh(last.states.controlsState))) {
      observations.push({ carState, controlsState });
      if (observations.length > capacity) observations.shift();
    }
    last = state;
  }

  // A sample belongs to an exposure only within that signal's own time
  // tolerance. Loss of its live source immediately invalidates the history.
  function nearest(topic: 'carState' | 'controlsState', eof: bigint, now: number) {
    const latest = last?.states[topic];
    if (!latest || !fresh(latest) || now >= last!.receivedAtMs + latest.ttl_ms - latest.age_ms) return;
    let best: StateSample | undefined;
    let distance = BigInt(latest.ttl_ms) * nsPerMs;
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

  function match(now: number) {
    const id = presented === undefined ? undefined : mappings.get(presented);
    const exposure = id === undefined ? undefined : exposures.get(id);
    const calibration = last?.states.liveCalibration;
    if (!last || !calibration || !exposure || now >= exposure.expires
      || now >= last.receivedAtMs + calibration.ttl_ms - calibration.age_ms) return;
    const carState = nearest('carState', exposure.eof, now);
    const controlsState = nearest('controlsState', exposure.eof, now);
    if (carState || controlsState) return { carState, controlsState, expires: exposure.expires };
  }

  return {
    reset, receive, match,
    mapping: (id: number, rtp: number) => remember(mappings, rtp, id),
    frame: (rtp: number | undefined) => { presented = rtp; },
  };
}
