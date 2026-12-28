import { bit, float, i16, type LogEvent } from '../replay/framing.ts';
import { services } from '../replay/timeline.ts';
import type { TripSignal } from './types.ts';

// Event union discriminants in cereal/log.capnp. Neither service anchors
// the replay clock, so keep them out of timeline's display services.
const carParams = 67;
const onroadEvents = 132;
// CarState.GearShifter: drive, reverse, sport, low, eco, manumatic.
const drivingGears = new Set([2, 4, 5, 6, 8, 9]);

/** Read the original event before replay sampling. No borrowed views escape. */
export function tripSignal(event: LogEvent): TripSignal | undefined {
  const { logMonoTime: time, discriminant: tag } = event;
  if (!event.valid || !time) return;
  if (tag === onroadEvents) {
    // Preserve empty snapshots for rising-edge detection across messages.
    let fcw = false, ldw = false, distracted = false;
    event.readList(data => {
      const name = i16(data, 0); // OnroadEvent.EventName
      if (name === 59 || name === 65) fcw = true; // stockFcw, fcw
      if (name === 53) ldw = true;
      if (name === 45 || (name !== undefined && name >= 33 && name <= 38)) distracted = true;
    });
    return { type: 'warnings', time, fcw, ldw, distracted };
  }
  if (tag !== services.carState && tag !== services.selfdriveState && tag !== carParams) return;
  const payload = event.payload();
  if (!payload) return;
  const { data } = payload;
  if (tag === services.selfdriveState) {
    const enabled = bit(data, 16);
    const active = bit(data, 17);
    if (enabled === undefined || active === undefined) return;
    return { type: 'control', time, enabled, active };
  }
  if (tag === carParams) {
    const steerRatio = float(data, 7);
    const wheelbase = float(data, 5);
    return {
      type: 'params', time,
      steerRatio: steerRatio && steerRatio > 0 ? steerRatio : undefined,
      wheelbase: wheelbase && wheelbase > 0 ? wheelbase : undefined,
    };
  }

  const speed = float(data, 0); // CarState.vEgo (m/s), same range as replay
  if (speed === undefined || Math.abs(speed) > 150) return;
  return {
    type: 'car', time, speed: Math.max(0, speed), accel: float(data, 7),
    steeringDeg: float(data, 4), yawRate: float(data, 9),
    drivingGear: drivingGears.has(i16(data, 5) ?? 0),
    gasPressed: !!bit(data, 64), brakePressed: !!bit(data, 65),
    steeringPressed: !!bit(data, 66), standstill: !!bit(data, 67),
  };
}
