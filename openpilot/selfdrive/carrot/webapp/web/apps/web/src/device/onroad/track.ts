import type { OnroadScreen, OnroadShot } from './screen';

/** Values of one recorded segment, about twenty a second. */
export type OnroadRecord = {
  /** Milliseconds on the clock of the segment's video, rising. */
  times: Float64Array;
  /** Where each entry starts in `bytes`, and the end of the last one. */
  offsets: Uint32Array;
  bytes: Uint8Array;
};

/** A longer step than this is a jump. */
const jumpMs = 1000;
/** The video gives microseconds, the log rounded milliseconds. */
const slackMs = 2;
/** After a jump the screen sees this much before it, so that nothing pops up or slides in. */
const leadMs = 2000;

export class OnroadTrack {
  readonly record: OnroadRecord;
  private screen?: OnroadScreen;
  private at = -1;
  private video = false;

  constructor(record: OnroadRecord) {
    this.record = record;
  }

  get empty() {
    return !this.record.times.length;
  }

  /** Brings the screen to the values of `ms`. False when the log has none there. Draw afterwards. */
  show(screen: OnroadScreen, ms: number, shot: OnroadShot): boolean {
    const { times } = this.record;
    // The first values may come a little after the first picture.
    const to = Math.max(0, this.count(ms + slackMs) - 1);
    if (this.empty || Math.abs(ms - times[to]) > jumpMs) return false;
    let from = this.at + 1;
    if (screen !== this.screen || to < this.at || times[to] - times[this.at] > jumpMs) {
      screen.reset();
      from = this.count(times[to] - leadMs);
    } else if (to === this.at && shot.video !== this.video) {
      from = to; // the same values, now with or without a picture under them
    }
    [this.screen, this.at, this.video] = [screen, to, shot.video];
    for (let i = from; i <= to; i++) {
      if (!screen.step(this.values(i), times[i] / 1000, shot)) return false;
    }
    return true;
  }

  private values(i: number) {
    const { offsets, bytes } = this.record;
    return bytes.subarray(offsets[i], offsets[i + 1]);
  }

  /** How many entries are at or before `ms`. */
  private count(ms: number) {
    const { times } = this.record;
    let low = 0;
    let high = times.length;
    while (low < high) {
      const mid = (low + high) >>> 1;
      if (times[mid] <= ms) low = mid + 1;
      else high = mid;
    }
    return low;
  }
}
