// Motion blur: what lies on the road is drawn as a camera would see it whose shutter is open for a moment. A dash becomes a
// brush stroke that is whole only in its middle and thins out toward both ends; it goes by without a flicker. Plain calculation.
import { smooth } from './model.js';

export const SHUTTER_S = 1 / 12;
const STILL_M = 0.9, MOST_M = 2.4, HAIR = 0.35;
const TAIL_S = 1 / 24, TAIL_MOST_M = 1.5, TAIL_FROM = 6, TAIL_FULL = 16;

/** Metres from nothing to whole at either end of a dash, going so fast (m/s). */
export const dashSoft = (speed) => Math.min(MOST_M, Math.hypot(speed * SHUTTER_S, STILL_M));
/** The trail of a car that goes by, as fast as that from us (m/s): { long (m), alpha }. */
export const tailOf = (rush) => ({ long: Math.min(TAIL_MOST_M, Math.abs(rush) * TAIL_S), alpha: 0.25 * smooth(Math.abs(rush), TAIL_FROM, TAIL_FULL) });

/** Dashes of `length` metres, one every `period`, twice through a box of half `soft`, for a shader: float dashAlpha(s, soft): how much of one there is s metres after
 * the beginning of one; float dashWide(alpha): how wide it is there, as a share of its width. */
export const DASH_GLSL = (length, period) => {
  const f = (v) => v.toFixed(4);
  return `
float twice(float x) {
  float n = floor(x / ${f(period)}), r = x - n * ${f(period)};
  return ${f(length * period / 2)} * n * (n - 1.0) + n * ${f(length * (period - length / 2))} + n * ${f(length)} * r + (r < ${f(length)} ? 0.5 * r * r : ${f(length)} * (r - ${f(length / 2)}));
}
float dashAlpha(float s, float soft_) {
  float h = 0.5 * soft_;
  s = mod(s, ${f(period)});
  return clamp((twice(s + h) - 2.0 * twice(s) + twice(s - h)) / (h * h), 0.0, 1.0);
}
float dashWide(float a) { return ${f(HAIR)} + ${f(1 - HAIR)} * a; }
`;
};
