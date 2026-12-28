import { readDashcamFile } from '@carrot/protocol';
import { openRecorder, recordBuffers } from '../../onroad/record';
import { decodeLog } from './decompress';
import { TimelineBuilder } from './timeline';
import { RecordedSignals } from './signals';
import { indexEvents } from './events';
import { tripSignal } from '../trip/decode';
import { TripAccumulator } from '../trip/totals';
import type { Input } from './session';

/** The drawn screen is an extra. Without it the video and the analysis still work. */
async function openScreen() {
  let recorder = await openRecorder().catch(() => undefined);
  return {
    push(chunk: Uint8Array) {
      try { recorder?.push(chunk); } catch { recorder = undefined; }
    },
    finish(timeline: Parameters<NonNullable<typeof recorder>['finish']>[0]) {
      try { return recorder?.finish(timeline); } catch { return undefined; }
    },
  };
}

self.onmessage = async ({ data }: MessageEvent<Input>) => {
  const { segment, index, file, summary } = data;
  try {
    const { format } = file;
    if (format !== 'raw' && format !== 'zstd' && format !== 'bzip2') throw new Error();
    const trip = summary && new TripAccumulator(summary.item, summary.previous);
    const recorder = trip ? undefined : await openScreen();
    const signals = new RecordedSignals();
    const timeline = new TimelineBuilder(index, event => {
      if (!trip) return signals.push(event);
      const signal = tripSignal(event);
      if (signal) trip.push(signal);
    });
    await readDashcamFile(segment, file, stream => decodeLog(stream, format, chunk => {
      timeline.push(chunk);
      recorder?.push(chunk);
    }));
    const base = timeline.finish();
    if (trip) {
      self.postMessage(trip.finish(base) ?? null);
      return;
    }
    const samples = signals.finish(base);
    const screen = recorder?.finish(base);
    self.postMessage({ ...base, samples, events: indexEvents(samples), screen }, { transfer: screen ? recordBuffers(screen) : [] });
  } catch {
    // A corrupt or incomplete stream must not publish a partial timeline.
    self.postMessage(null);
  }
};
