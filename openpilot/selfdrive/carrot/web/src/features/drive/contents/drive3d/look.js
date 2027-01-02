// How the road is painted, and how large the cars are on it: measured on photographs of a real FSD screen, with the cars at the same size.
import { REAR_M, smooth } from './model.js';

/** Every car is drawn at this share of its size, ours too: it fills a little more than half of its lane. The road stays as it is.
 * NOSE_M: our front bumper then. */
export const CAR_SCALE = 0.9, EGO_LENGTH_M = 5.23 * CAR_SCALE, NOSE_M = REAR_M + EGO_LENGTH_M;
/** Bright up to here, then softly gone on the way to the horizon. */
export const CLEAR_M = 40;
/** Lines far to our side are fainter: whole up to 9 m from the middle of our lane, half from 18 m on. */
export const aside = (off) => 1 - 0.5 * smooth(Math.abs(off), 9, 18);
/** Our path is brightest at our bumper and has its far colour from so many metres ahead of it (from, to). */
export const TURN_M = Object.freeze([1, 10]);
/** Where the road ends there is one thin line and a faint band outside of it. EDGE_RISE: metres outside where it begins, is whole, begins to go and is gone. */
export const EDGE_WIDE_M = 0.9, EDGE_LINE_M = 0.1, EDGE_RISE = Object.freeze([0, 0.12, 0.12, EDGE_WIDE_M]);
/** Metres of paint and how often (how soft its ends are: blur.js); the width of a solid and a dashed line; half the width of our way; how thick a far line stays, in pixels' share. */
export const DASH = Object.freeze({ length: 4, period: 6.4 }), WIDTH = Object.freeze({ solid: 0.12, dashed: 0.19 }), PATH_HALF_M = 0.85, LEAST = 0.8;
