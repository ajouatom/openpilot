// Signs as in openpilot. Pitch + looks down, yaw + looks left, roll + is clockwise from the driver's seat.
export const mountAxes = ['pitch', 'roll', 'yaw'] as const;
export type MountAxis = (typeof mountAxes)[number];
export type MountPose = Record<MountAxis, number>;
export type MountReading = Record<MountAxis, number | null>;
export type MountWay = 'Up' | 'Down' | 'Left' | 'Right' | 'Cw' | 'Ccw';
export type MountLevel = 'good' | 'bad' | 'unknown';
export interface MountZone { up: number; down: number; yaw: number; roll: number; best: number }
export interface MountCheck {
  axis: MountAxis;
  /** The angle now and where the device points. Zero points nowhere. */
  angle: number | null;
  points?: MountWay;
  /** Degrees left to the best place and the way to turn. */
  amount: number;
  way: MountWay;
  level: MountLevel;
  close: boolean;
}

/** The limits of calibrationd.py. Roll is not calibrated there, so 2° is our own choice.
 *  The best pitch is the middle of what fits both the limits and the picture of that camera. */
export function mountZone(device?: string | null, camera?: string | null): MountZone {
  const four = device === 'mici';
  const wide = camera ? camera === 'os04c10' : four;
  return { up: four ? 8.2 : 5.2, down: four ? 12.7 : 9.7, yaw: 3.96, roll: 2, best: !wide ? 4.9 : four ? 3.6 : 2.3 };
}

const EDGE = 0.3; // A value must come this far inside before it counts as good again.
const CLOSE = 0.3; // Nothing more to turn within this.
const WAYS: Record<MountAxis, [MountWay, MountWay]> = { pitch: ['Down', 'Up'], roll: ['Cw', 'Ccw'], yaw: ['Left', 'Right'] };

const tenth = (value: number) => Math.round(Math.abs(value) * 10) / 10;

/** `doubt` is how far the pitch may be off, and a value that close to a limit gets no verdict.
 *  Null trusts nothing: the numbers stay without a verdict. */
export function checkMount(seen: MountReading, zone: MountZone, doubt: number | null, before: MountCheck[] = []): MountCheck[] {
  const range = { pitch: [-zone.up, zone.down], roll: [-zone.roll, zone.roll], yaw: [-zone.yaw, zone.yaw] };
  return mountAxes.map((axis, index) => {
    const value = seen[axis];
    if (value === null) return { axis, angle: null, amount: 0, way: WAYS[axis][0], level: 'unknown', close: false };
    const angle = tenth(value), points = angle ? WAYS[axis][value > 0 ? 0 : 1] : undefined;
    const gap = value - (axis === 'pitch' ? zone.best : 0), amount = tenth(gap), way = WAYS[axis][gap > 0 ? 1 : 0];
    const check = { axis, angle, points, amount, way };
    if (doubt === null) return { ...check, level: 'unknown', close: false };
    const last = before[index];
    const spare = axis === 'pitch' ? doubt : 0, keep = last?.level === 'good' ? 0 : EDGE;
    const within = (by: number) => value >= range[axis][0] + by - 1e-6 && value <= range[axis][1] - by + 1e-6;
    const level = within(spare + keep) ? 'good' : spare && within(0) ? 'unknown' : 'bad';
    return { ...check, level, close: level === 'good' && amount <= CLOSE + (last?.close ? 0.2 : 0) };
  });
}

export function mountLevel(checks: MountCheck[]): MountLevel {
  if (checks.some(check => check.level === 'bad')) return 'bad';
  // The others may be missing until the car has driven. That does not hold up the mounting.
  return checks[mountAxes.indexOf('pitch')].level;
}
