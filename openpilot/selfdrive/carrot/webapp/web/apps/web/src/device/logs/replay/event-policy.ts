// Legacy route and replay policies use the same signed acceleration grades.
// Route totals read the original events. Replay draws a lower-rate timeline.
export const mergeGapMs = 1500;
export const maxPerKind = 60;

export type AccelerationKind = 'hardAccel' | 'overAccel' | 'hardBrake' | 'overDecel';

export function accelerationKind(value: number): AccelerationKind | undefined {
  if (value >= 1.5) return value >= 2.5 ? 'hardAccel' : 'overAccel';
  if (value <= -2) return value <= -3 ? 'hardBrake' : 'overDecel';
}
