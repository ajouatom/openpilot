// Runs in the log worker. Turns a decompressed log into the values the drive screen shows.
import moduleUrl from '@vision/carrot_replay.wasm?url';
import { createEventClock, type Timeline } from '../logs/replay/timeline';
import { compile, type Exports, once, write } from './module';
import type { OnroadRecord } from './track';

type ReplayExports = Exports & {
  replay_open(zoneMinutes: number): void;
  replay_feed(): number;
  replay_finish(): number;
  replay_values(): number;
  replay_ends(): number;
  replay_times(): number;
  replay_frames(): number;
};

export interface OnroadRecorder {
  /** Bytes of the log, cut anywhere. */
  push(chunk: Uint8Array): void;
  finish(timeline: Pick<Timeline, 'originNs' | 'frames'>): OnroadRecord;
}

const noFrame = 0xffff_ffff;
const load = once(() => compile(moduleUrl));

export async function openRecorder(): Promise<OnroadRecorder> {
  const wasm = (await WebAssembly.instantiate(await load())).exports as ReplayExports;
  wasm.replay_open(-new Date().getTimezoneOffset());
  let readable = true;
  return {
    push(chunk) {
      if (!readable) return;
      write(wasm, chunk);
      readable = wasm.replay_feed() !== 0;
    },
    finish(timeline) {
      const count = wasm.replay_finish();
      const { buffer } = wasm.memory;
      const ends = new Uint32Array(buffer, wasm.replay_ends() >>> 0, count);
      const logged = new BigUint64Array(buffer, wasm.replay_times() >>> 0, count);
      const frames = new Uint32Array(buffer, wasm.replay_frames() >>> 0, count);
      const values = new Uint8Array(buffer, wasm.replay_values() >>> 0, count ? ends[count - 1] : 0);

      const clock = createEventClock(timeline);
      const times: number[] = [];
      const offsets = [0];
      const bytes = new Uint8Array(values.length);
      let used = 0;
      for (let i = 0; i < count; i++) {
        const ms = clock(logged[i], frames[i] === noFrame ? undefined : frames[i]);
        // Times come from two clocks, so one can fall behind the entry before it.
        if (ms <= (times.at(-1) ?? -1)) continue;
        const one = values.subarray(i ? ends[i - 1] : 0, ends[i]);
        bytes.set(one, used);
        used += one.length;
        times.push(ms);
        offsets.push(used);
      }
      return { times: Float64Array.from(times), offsets: Uint32Array.from(offsets), bytes: bytes.slice(0, used) };
    },
  };
}

export function recordBuffers({ times, offsets, bytes }: OnroadRecord): Transferable[] {
  return [times.buffer, offsets.buffer, bytes.buffer];
}
