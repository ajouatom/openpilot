import { checkMount, mountLevel, mountZone, type MountCheck, type MountLevel, type MountPose, type MountReading, type MountZone } from './model.ts';

/** One look at the device. Null is missing or too old. */
export interface MountInput {
  nowMs: number;
  started: boolean | null;
  device: string | null;
  camera: string | null;
  speedMps: number | null;
  /** Forward, right and down, in m/s². The time is the sensor's own. */
  lean: { timeMs: number; force: readonly number[]; shake: number } | null;
  /** The calibration that openpilot learned while driving, in degrees. */
  learned: Learned | null;
}
export interface Learned { pitch: number; yaw: number }
export type MountNote = 'wait' | 'off' | 'nosensor' | 'shaky' | 'learning' | 'parked' | 'moved' | 'live' | 'sample';
export interface MountState { note: MountNote; seen: MountReading; zone: MountZone; checks: MountCheck[]; level: MountLevel; trusted: boolean }

// Measured in 15 recorded drives. Gravity in a parked car was off by 1.9° on average
// and 3.8° at most, because the road and the car lean too. Within this much of a limit there is no verdict.
const PARKED = 4;
const SETTLE = 1500; // The lean needs this long to come to rest after a stop.
const HANDLED = 1.5; // A parked car does not lean the device this far. A hand does.
const JOLT = 2.5; // m/s² within 100 ms. The highest in a parked car was 0.8.
const RELEARNED = 0.1; // The saved angle is rounded, so it may differ this much from the same one live.
const GRAVITY = 9.81;
const degrees = (radians: number) => radians * 180 / Math.PI;
const nothing: MountReading = { pitch: null, roll: null, yaw: null };

export const emptyMount = (): MountState => {
  const zone = mountZone();
  return { note: 'wait', seen: nothing, zone, checks: checkMount(nothing, zone, null), level: 'unknown', trusted: false };
};

export function leanOf([forward, right, down]: readonly number[]) {
  return { pitch: degrees(Math.atan2(-forward, Math.hypot(right, down))), roll: degrees(Math.atan2(-right, -down)) };
}

/** Turns the readings of one page visit into angles that may be trusted. */
export function createMountSensor() {
  type Lean = { pitch: number; roll: number };
  let since: number | undefined; // when the sensor went missing
  let sampleMs = 0, phaseMs = 0, driving: boolean | undefined;
  let lean: Lean | undefined, rough = 0;
  // While the device stays in place, a learned angle and the gravity seen with it
  // cancel the slope of the road. Later changes are then exact.
  let anchor: Learned & { lean: Lean } | undefined;
  // The learned angle of a place that the device has left.
  let left: Learned | undefined;
  let checks: MountCheck[] = [];

  function follow(input: MountInput) {
    const { lean: sample, speedMps } = input;
    if (!sample || sample.timeMs === sampleMs) return;
    const gap = sample.timeMs - sampleMs;
    sampleMs = sample.timeMs;
    const raw = leanOf(sample.force);
    const moving = (speedMps ?? 0) > 0.3;
    if (!lean || gap > 1000 || gap < 0 || moving !== driving) {
      if (moving || gap > 3000) anchor = undefined;
      driving = moving;
      phaseMs = 0;
      rough = 0;
      lean = raw;
      return;
    }
    phaseMs += gap;
    const step = gap / 1000;
    for (const axis of ['pitch', 'roll'] as const) {
      const change = raw[axis] - lean[axis];
      // Quick with the hand, calm at rest. On the road only a long average means anything.
      const pace = moving ? 20 : 0.15 + 0.65 / (1 + (change / 0.6) ** 2);
      lean[axis] += change * step / (pace + step);
    }
    const jolt = sample.shake > JOLT || Math.abs(Math.hypot(...sample.force) - GRAVITY) > 1;
    rough += (Number(jolt) - rough) * step / (0.6 + step);
  }

  const fits = (learned: Learned) => !!lean && Math.abs(lean.pitch - learned.pitch) <= PARKED;

  function place({ learned }: MountInput) {
    if (left && learned && Math.hypot(learned.pitch - left.pitch, learned.yaw - left.yaw) > RELEARNED) left = undefined;
    if (!lean || driving) return;
    if (anchor) {
      if (rough > 0.3 || Math.hypot(lean.pitch - anchor.lean.pitch, lean.roll - anchor.lean.roll) > HANDLED) left = { pitch: anchor.pitch, yaw: anchor.yaw };
    } else if (learned && !left && phaseMs > SETTLE && fits(learned)) {
      anchor = { lean: { ...lean }, ...learned };
    }
  }

  function look(input: MountInput): { note: MountNote; seen: MountReading; doubt?: number } {
    const { learned } = input;
    if (input.started === false) return { note: 'off', seen: nothing };
    if (!input.lean || !lean) {
      since ??= input.nowMs;
      return { note: input.nowMs - since > 3000 ? 'nosensor' : 'wait', seen: nothing };
    }
    since = undefined;
    if (driving) {
      if (!learned || left) return { note: 'learning', seen: nothing };
      return { note: 'live', seen: { ...learned, roll: phaseMs > 8000 ? lean.roll : null }, doubt: 0 };
    }
    if (rough > 0.5) return { note: 'shaky', seen: { ...lean, yaw: null } };
    if (!anchor && learned && !left && phaseMs <= SETTLE && fits(learned)) return { note: 'live', seen: { ...learned, roll: lean.roll }, doubt: 0 };
    if (!anchor) return { note: 'parked', seen: { ...lean, yaw: null }, doubt: PARKED };
    const seen = { pitch: anchor.pitch + lean.pitch - anchor.lean.pitch, roll: lean.roll, yaw: left ? null : anchor.yaw };
    return { note: left ? 'moved' : 'live', seen, doubt: 0 };
  }

  return {
    next(input: MountInput): MountState {
      if (input.started === false) anchor = lean = undefined;
      follow(input);
      place(input);
      const { note, seen, doubt = null } = look(input);
      const full = mountZone(input.device, input.camera), spare = doubt ?? 0;
      checks = checkMount(seen, full, doubt, checks);
      // The picture shows only the part that is sure.
      const zone = { ...full, up: full.up - spare, down: full.down - spare };
      return { note, seen, zone, checks, level: mountLevel(checks), trusted: doubt !== null };
    },
  };
}

/** The pose that the sample control turns by hand. Only a PC without sensors shows it. */
export function createSample() {
  const pose: MountPose = { pitch: 12.4, roll: 6.5, yaw: -5.6 };
  const limit = { pitch: [-25, 30], roll: [-30, 30], yaw: [-25, 25] } as const;
  let checks: MountCheck[] = [];
  return {
    pose: pose as Readonly<MountPose>,
    move(delta: MountPose) {
      for (const axis of ['pitch', 'roll', 'yaw'] as const) {
        pose[axis] = Math.min(limit[axis][1], Math.max(limit[axis][0], pose[axis] + delta[axis]));
      }
    },
    read(): MountState {
      const zone = mountZone(), seen = { ...pose };
      checks = checkMount(seen, zone, 0, checks);
      return { note: 'sample', seen, zone, checks, level: mountLevel(checks), trusted: true };
    },
  };
}
export type MountSample = ReturnType<typeof createSample>;
