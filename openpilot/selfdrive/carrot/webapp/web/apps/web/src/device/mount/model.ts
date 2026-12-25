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
  /** Degrees left to the best place. */
  amount: number | null;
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

/** Values that are not trusted keep their numbers without a verdict. */
export function checkMount(seen: MountReading, zone: MountZone, trusted: boolean, before: MountCheck[] = []): MountCheck[] {
  const range = { pitch: [-zone.up, zone.down], roll: [-zone.roll, zone.roll], yaw: [-zone.yaw, zone.yaw] };
  return mountAxes.map((axis, index) => {
    const value = seen[axis];
    const gap = value === null ? 0 : value - (axis === 'pitch' ? zone.best : 0);
    const way = WAYS[axis][gap > 0 ? 1 : 0];
    if (value === null) return { axis, amount: null, way, level: 'unknown', close: false };
    const amount = Math.round(Math.abs(gap) * 10) / 10;
    if (!trusted) return { axis, amount, way, level: 'unknown', close: false };
    const last = before[index];
    const keep = last?.level === 'good' ? 0 : EDGE;
    const inside = value >= range[axis][0] + keep - 1e-6 && value <= range[axis][1] - keep + 1e-6;
    return { axis, amount, way, level: inside ? 'good' : 'bad', close: amount <= CLOSE + (last?.close ? 0.2 : 0) };
  });
}

export function mountLevel(checks: MountCheck[]): MountLevel {
  const known = checks.filter(check => check.level !== 'unknown');
  if (!known.length) return 'unknown';
  return known.every(check => check.level === 'good') ? 'good' : 'bad';
}
