// Seconds. What is left to play when the next picture comes has to cover the unevenness of the network and the
// time of the decoder. Nobody knows either beforehand, so every stall asks for more and a long calm for less.
const leastSpare = 0.04;
const mostSpare = 0.2;
const step = 0.03;
const slack = 0.04;
const calmMs = 30_000;
const judgeMs = 2000;
// The start and a jump wait, too.
const settleMs = 1000;

/** Decides how fast a live video plays, so that it stays close to the newest picture without stalling. */
export function createPace(started: number) {
  let wanted = leastSpare;
  /** The last stall or jump, or the last time that less was asked for. */
  let settled = started;
  /** The least that was left, in this stretch of time and in the one before. */
  let least = Infinity;
  let before = 0;
  let judged = started;

  return {
    /** Ask whenever a new picture has come, with the seconds that are left without it. */
    rate(spare: number, now: number) {
      if (now - settled > calmMs) {
        wanted = Math.max(leastSpare, wanted - step);
        settled = now;
      }
      if (now - judged > judgeMs) [before, least, judged] = [least, Infinity, now];
      least = Math.min(least, spare);
      return spare < wanted ? 0.94 : Math.min(before, least) > wanted + slack ? 1.06 : 1;
    },
    /** There was nothing left to play. */
    stalled(now: number) {
      if (now - settled < settleMs) return;
      wanted = Math.min(wanted + step, mostSpare);
      settled = now;
    },
    jumped(now: number) { settled = now; },
  };
}
