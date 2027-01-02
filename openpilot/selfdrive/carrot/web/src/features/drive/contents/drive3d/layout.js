// The road over the whole slot and quiet type on it: where everything goes. Lengths are design pixels; W x H is the design's size, `scale` CSS pixels to one of them.
import { EGO_DEPTH, EYE_M } from './model.js';

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const LENS_PX = 486.5;      // what the road's measures in pixels were made for: this many of them to a metre at a metre's distance
/** The camera over the whole picture: the horizon and our rear wheels at these shares of its height, the wheels always above `low`. lens: `eye` metres up and `back`
 * metres behind our rear bumper, looking down by `tilt` degrees. [left, right]: what is shown of the road (`reach`: metres to either side at our rear),
 * `fade` of it melting away at either side. scale: how large what is written on the road is. */
function scene(W, H, { horizon, wheels, low, eye = 10, back = 16, tilt = 23, flat = EYE_M, reach = Infinity }) {
  const top = horizon * H, high = Math.max(20, Math.min(wheels * H, low) - top), down = tilt * Math.PI / 180, k = high / flat, half = Math.min(W / 2, reach * k);
  const focal = high / (Math.tan(down) + Math.tan(Math.atan2(eye, back) - down));
  return { w: W, h: H, cx: W / 2, low, lens: { eye, back, tilt: down, focal, cy: top + focal * Math.tan(down) }, scale: k * EGO_DEPTH / LENS_PX, left: W / 2 - half, right: W / 2 + half, fade: half * 0.14 };
}

export const CARD = { h: 52, r: 10 };
/** The left column's lines, from its top: the gears, the speed (size), its unit, what openpilot does, what it holds, then the limit's sign of
 * radius r. turn: the next turn's box beside the speed. */
const COLUMN = Object.freeze({
  land: Object.freeze({ size: 88, gears: 13, unit: 13, state: 15, set: 13, r: 23, digits: 18, gap: 24, turn: { dy: 26, h: 58, value: 21, road: 13.5, most: 190 } }),
  port: Object.freeze({ size: 76, gears: 13, unit: 13, state: 15, set: 13, r: 23, digits: 18, gap: 14, turn: { dy: 27, h: 58, value: 21, road: 13.5, most: 110 } }),
  small: Object.freeze({ size: 54, gears: 12, unit: 11, state: 13, set: 0, r: 17, digits: 14, gap: 14, turn: { dy: 20, h: 48, value: 18, road: 12, most: 120 } }),
});
/** land: a wide or squarish slot; port: an upright one; small: with the speed, the state and the next turn only. card: whether the way to go has one.
 * insets: what the device keeps free (rounded corners, the camera, the home bar), in CSS pixels. */
export function layoutOf(w, h, { card = false, insets = {} } = {}) {
  w = Math.max(1, w); h = Math.max(1, h);
  const aspect = w / h, upright = aspect < 0.8, small = h < 300 || (upright ? h < 640 || w < 300 : w < 600), column = COLUMN[small ? 'small' : upright ? 'port' : 'land'];
  // as large as drawn on a phone or larger: words never shrink to fit a design made for a bigger screen
  const H = small ? Math.max(h, 320 / aspect, 190) : upright ? Math.max(390 / aspect, 780) : clamp(h, Math.max(430, 760 / aspect), Math.max(540, 880 / aspect));
  const W = H * aspect, scale = h / H, side = (name, own) => { const at = (insets[name] || 0) / scale; return at > 0 ? Math.max(own, at + 8) : own; };
  const m = small ? 14 : upright ? 20 : 28, left = side('left', m), right = W - side('right', m), top = side('top', small ? 12 : upright ? 18 : 24), floor = H - side('bottom', small ? 10 : upright ? 66 : 16);      // (upright: the page's button is under the card and the alert)
  // the road does not move when the card comes or goes: it leaves room for it, and for an alert
  const free = floor - (small ? 0 : upright ? 126 : 84), cw = upright ? W - side('left', 16) - side('right', 16) : clamp((right - left - 8) / 2, 220, 330);
  const L = { small, upright, W, H, scale, ui: small ? 0.7 : upright ? 0.8 : 0.85, left, right, top, column, card: card && !small ? { x: upright ? side('left', 16) : (W - cw) / 2, y: floor - CARD.h, w: cw, h: CARD.h } : null };
  L.scene = scene(W, H, { low: small ? floor - 64 : free - 36, ...(upright ? { horizon: 0.28, wheels: 0.68, eye: 7.5, back: 13.2 } : { horizon: 0.18, wheels: small ? 0.74 : 0.64, flat: 9, reach: 28 }) });
  L.info = L.card ? L.card.y : floor;         // what is written on the road stays above this
  // seen from above the road would run under the words at the top left and out of the picture's top: it melts away there
  L.scene.quiet = { x: left + column.size * 1.5, y: top + column.size * 2.75, soft: column.size * 0.6, top: upright ? H * 0.1 : 0, from: upright ? H * 0.2 : H * 0.09 };
  L.alert = { cx: W / 2, top: floor - (small ? 60 : 84), below: H - floor, over: H * 0.14 };                // an alert takes the card's place, never the road's; in reverse it is over the car
  return L;
}
