import type { ReplaySample } from './data.ts';
import type { LogEvent, Struct } from './framing.ts';
import { createEventClock, services, type Timeline } from './timeline.ts';

type Signals = Omit<ReplaySample, 'timeMs'>;
type Reading = { time: bigint; fields: Signals };
type Decoder = (payload: Struct) => Signals;

// openpilot/cereal/log.capnp and opendbc_repo/opendbc/car/car.capnp.
// All offsets below are field.proto.slot.offset in pycapnp, in units of the
// field type. Old messages may have shorter data or pointer sections.
function bit(data: DataView, slot: number) {
  if (slot < data.byteLength * 8) return Boolean(data.getUint8(slot >> 3) & (1 << (slot & 7)));
}

function i16(data: DataView, slot: number) {
  if ((slot + 1) * 2 <= data.byteLength) return data.getInt16(slot * 2, true);
}

function i32(data: DataView, slot: number) {
  if ((slot + 1) * 4 <= data.byteLength) return data.getInt32(slot * 4, true);
}

function float(data: DataView, slot: number) {
  if ((slot + 1) * 4 > data.byteLength) return;
  const value = data.getFloat32(slot * 4, true);
  if (Number.isFinite(value)) return value;
}

function kph(mps?: number) {
  if (mps !== undefined && Math.abs(mps) <= 150) return mps * 3.6;
}

function setting(value?: number) {
  // selfdrive/car/cruise.py V_CRUISE_UNSET = 255.
  if (value !== undefined && value > 0 && value < 255) return value;
}

// CarState.GearShifter, excluding unknown and unrecognized future values.
const gears = [undefined, 'P', 'D', 'N', 'R', 'S', 'L', 'B', 'E', 'M'];

function carState({ data, child }: Struct): Signals {
  const cruise = child(2)?.data; // cruiseState.speed is m/s, vCruise[Cluster] is km/h.
  const stock = cruise && bit(cruise, 0) ? kph(float(cruise, 1)) : undefined;
  const gap = i16(data, 44); // pcmCruiseGap
  return {
    speedKph: kph(float(data, 0)), // vEgo
    steeringDeg: float(data, 4), // steeringAngleDeg
    accelMps2: float(data, 7), // aEgo
    gear: gears[i16(data, 5) ?? 0],
    setSpeedKph: setting(float(data, 19)) ?? setting(float(data, 18)) ?? setting(stock),
    speedLimitKph: setting(float(data, 23)),
    followingGapLevel: gap && gap > 0 && gap <= 4 ? gap : undefined,
  };
}

function radarState({ child }: Struct): Signals {
  const lead = child(1)?.data; // RadarState.leadOne
  if (!lead) return {};
  const status = bit(lead, 321);
  if (status === false) return { lead: null };
  const distanceM = float(lead, 0); // dRel
  const relSpeedKph = kph(float(lead, 2)); // vRel
  if (!status || distanceM === undefined || distanceM <= 0 || relSpeedKph === undefined) return {};
  const speedKph = kph(float(lead, 4)); // vLead
  return { lead: { distanceM, relSpeedKph, ...(speedKph !== undefined && speedKph >= 0 && { speedKph }) } };
}

function selfdriveState({ data }: Struct): Signals {
  const personality = i16(data, 5);
  const sound = i16(data, 4);
  return {
    engaged: bit(data, 16), // enabled
    followingGapLevel: personality !== undefined && personality >= 0 && personality < 4 ? personality + 1 : undefined,
    // selfdrived/events.py: radarCutin warning -> AudibleAlert.radarCutin.
    cutIn: sound === undefined ? undefined : sound === 35,
  };
}

function controlsState({ data }: Struct): Signals {
  // ControlsState.deprecated: modern messages leave these slots zeroed.
  const cluster = float(data, 46);
  const cruise = float(data, 23);
  const enabled = bit(data, 704);
  if (!enabled && !cluster && !cruise) return {};
  return { engaged: enabled, setSpeedKph: setting(cluster) ?? setting(cruise) };
}

function lateralPlan({ data }: Struct): Signals {
  const state = i16(data, 16);
  const direction = i16(data, 17);
  if (state === 0 || state === 1) return { laneChange: 'none' };
  if (state !== 2 && state !== 3) return {}; // laneChangeStarting / laneChangeFinishing
  return { laneChange: direction === 1 ? 'left' : direction === 2 ? 'right' : undefined };
}

function carrotMan({ data }: Struct): Signals {
  // Match cruise.py's live-source guard: nRoadLimitSpeed can retain a boot
  // default or an old road's limit. xSpdLimit is a separate speed alert.
  const active = i32(data, 0);
  if (active !== 1 && active !== 2 && !bit(data, 645)) return {}; // externalRouteActive
  return { speedLimitKph: setting(i32(data, 1)) };
}

function carrotNavi({ child }: Struct): Signals {
  const speed = child(6)?.data;
  if (!speed || !bit(speed, 32)) return {}; // roadLimitValid
  return { speedLimitKph: setting(i16(speed, 3)) };
}

// Later sources take precedence for shared fields (set speed, gap, road limit).
const decoders = new Map<number, Decoder>([
  [services.controlsState, controlsState], [services.carState, carState],
  [services.selfdriveState, selfdriveState], [services.radarState, radarState],
  [services.lateralPlan, lateralPlan], [services.carrotMan, carrotMan],
  [services.carrotNavi, carrotNavi],
]);

const intervalNs = 50_000_000n;
const maxBuckets = 4096; // 180 s timeline at 20 Hz plus pre-roll

export class RecordedSignals {
  // A frame's storage is borrowed. Keep only the latest scalar readings per
  // source and 50 ms interval, even if services arrive out of time order.
  private readonly buckets = new Map<bigint, Map<number, Reading>>();

  push(event: LogEvent) {
    const { discriminant: tag, logMonoTime: time } = event;
    const decode = decoders.get(tag);
    if (!time || !decode) return;
    const key = time / intervalNs;
    let bucket = this.buckets.get(key);
    if (!bucket) {
      if (this.buckets.size >= maxBuckets) throw new Error('Too many replay signal intervals');
      bucket = new Map();
      this.buckets.set(key, bucket);
    }
    const previous = bucket.get(tag);
    const payload = event.valid && event.payload();
    const fields = payload ? decode(payload) : {};
    // Preserve short radarCutin alerts even when a later frame clears the sound.
    if (previous && previous.time > time) {
      if (fields.cutIn && previous.fields.cutIn !== undefined) previous.fields.cutIn = true;
      return;
    }
    if (previous?.fields.cutIn && fields.cutIn !== undefined) fields.cutIn = true;
    for (const key of Object.keys(fields) as (keyof Signals)[]) {
      if (fields[key] === undefined) delete fields[key];
    }
    bucket.set(tag, { time, fields });
  }

  finish(timeline: Timeline): ReplaySample[] {
    const clock = createEventClock(timeline);
    const origin = BigInt(timeline.originNs);
    const latest = new Map<number, Reading>();
    const samples: ReplaySample[] = [];
    for (const key of [...this.buckets.keys()].sort((a, b) => Number(a - b))) {
      // Timestamp each snapshot at its last observation, never before it.
      let now = origin;
      for (const [tag, reading] of this.buckets.get(key)!) {
        latest.set(tag, reading);
        if (reading.time > now) now = reading.time;
      }
      const timeMs = clock(now);
      if (timeMs > timeline.durationMs) break;
      const sample: ReplaySample = { timeMs };
      for (const tag of decoders.keys()) {
        const reading = latest.get(tag);
        const lifetime = tag === services.carrotMan || tag === services.carrotNavi ? 1_000_000_000n
          : tag === services.lateralPlan ? 750_000_000n : 500_000_000n;
        if (reading && now - reading.time <= lifetime) Object.assign(sample, reading.fields);
      }
      if (samples.at(-1)?.timeMs === timeMs) samples.pop();
      // Emit one clearing snapshot on loss of all sources, never a blank tail.
      if (Object.keys(sample).length > 1 || Object.keys(samples.at(-1) ?? {}).length > 1) samples.push(sample);
    }
    return samples;
  }
}
