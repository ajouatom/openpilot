import type { StateSample } from '@carrot/protocol';

type Variant<T, K extends string> = T extends unknown ? K extends keyof T ? T : never : never;
/** The reading that carries a field, such as the model for its lane lines. */
export type ReadingWith<K extends string> = Variant<NonNullable<StateSample['payload']>, K>;
export type Model = ReadingWith<'laneLines'>;
export type RoadLine = Model['path'];
export type Point = { x: number; y: number };
/** Road frame metres (forward, right, down) to picture pixels. Nothing behind the lens. */
export type Project = (x: number, y: number, z: number) => Point | undefined;
export type Ribbon = { left: Point[]; right: Point[]; center: Point[] };
type Camera = { width: number; height: number; focal: number };

const wide: Camera = { width: 1928, height: 1208, focal: 2648 };
const compact: Camera = { width: 1344, height: 760, focal: 1141.5 };

/** Only the first device used one sensor for every road camera. Never guess for the others. */
export function roadCamera(sensor?: string | null, device?: string): Camera | undefined {
  if (sensor === 'os04c10') return compact;
  if (sensor === 'ar0231' || sensor === 'ox03c10' || (!sensor && device === 'tici')) return wide;
}

/** The encoder may scale the sensor picture, so the lens scales with the decoded size. */
export function createProjection(camera: Camera, [roll, pitch, yaw]: readonly number[],
  width: number, height: number): Project {
  const [sr, cr, sp, cp, sy, cy] = [roll, pitch, yaw].flatMap(v => [Math.sin(v), Math.cos(v)]);
  const depth = [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr];
  const right = [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr];
  const down = [-sp, cp * sr, cp * cr];
  const focalX = camera.focal * width / camera.width;
  const focalY = camera.focal * height / camera.height;
  return (x, y, z) => {
    const along = (axis: number[]) => axis[0] * x + axis[1] * y + axis[2] * z;
    const distance = along(depth);
    if (!(distance > 1e-3)) return;
    return { x: width / 2 + focalX * along(right) / distance, y: height / 2 + focalY * along(down) / distance };
  };
}

export function sampleLine(line: RoadLine, axis: 'y' | 'z', distance: number) {
  const { x } = line;
  const values = line[axis];
  const next = x.findIndex(v => v >= distance);
  if (next < 0) return values.at(-1);
  if (next === 0 || x[next] === x[next - 1]) return values[next];
  const ratio = (distance - x[next - 1]) / (x[next] - x[next - 1]);
  return values[next - 1] + (values[next] - values[next - 1]) * ratio;
}

/** End the line exactly at a distance so it does not jump between model points. */
function clip(line: RoadLine, distance: number): RoadLine {
  const end = line.x.findIndex(v => v > distance);
  if (end < 0) return line;
  if (end === 0) return { x: [], y: [], z: [] };
  const cut = (axis: 'y' | 'z') => [...line[axis].slice(0, end), sampleLine(line, axis, distance)!];
  return { x: [...line.x.slice(0, end), distance], y: cut('y'), z: cut('z') };
}

export function buildRibbon(project: Project, line: RoadLine, { halfWidth, distance, drop = 0, shift = 0 }:
  { halfWidth: number; distance: number; drop?: number; shift?: number }): Ribbon {
  const ribbon: Ribbon = { left: [], right: [], center: [] };
  const { x, y, z } = clip(line, distance);
  for (let i = 0; i < x.length; i++) {
    const at = (offset: number) => project(x[i], y[i] + shift + offset, z[i] + drop);
    const [left, center, right] = [at(-halfWidth), at(0), at(halfWidth)];
    if (!left || !center || !right) continue;
    // A crest hides the road behind it.
    const last = ribbon.center.at(-1);
    if (last && center.y > last.y) continue;
    ribbon.left.push(left);
    ribbon.center.push(center);
    ribbon.right.push(right);
  }
  return ribbon;
}

export function buildBarrier(project: Project, line: RoadLine, shift: number, distance: number): Ribbon {
  const ribbon: Ribbon = { left: [], right: [], center: [] };
  const { x, y, z } = clip(line, distance);
  for (let i = 0; i < x.length; i++) {
    const top = project(x[i], y[i] + shift, z[i] + 0.6);
    const bottom = project(x[i], y[i] + shift, z[i] + 1.15);
    if (!top || !bottom) continue;
    ribbon.left.push(top);
    ribbon.right.push(bottom);
  }
  return ribbon;
}

export function band({ left, right }: Ribbon, from: number, to: number): Ribbon {
  const between = (ratio: number) => left.map((point, i) => ({
    x: point.x + (right[i].x - point.x) * ratio, y: point.y + (right[i].y - point.y) * ratio,
  }));
  return { left: between(from), right: between(to), center: between((from + to) / 2) };
}

/** Ease by elapsed time, not by call, so frame spacing cannot change the response. */
export function easing(elapsedMs: number, constantMs: number) {
  if (!(elapsedMs >= 0) || elapsedMs >= 250) return 1;
  return 1 - Math.exp(-elapsedMs / constantMs);
}

export function easeLine(previous: RoadLine | undefined, next: RoadLine, amount: number): RoadLine {
  if (!previous || amount >= 1) return next;
  const mix = (axis: keyof RoadLine) => next[axis].map((value, i) => {
    const old = previous[axis][i];
    return old === undefined ? value : old + (value - old) * amount;
  });
  return { x: mix('x'), y: mix('y'), z: mix('z') };
}
