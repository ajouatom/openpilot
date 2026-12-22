import { readDashcamFile } from '@carrot/protocol';
import { decodeLog } from './decompress';
import { TimelineBuilder } from './timeline';
import { RecordedSignals } from './signals';
import { indexEvents } from './events';
import { tripSignal } from '../trip/decode';
import { TripAccumulator } from '../trip/totals';
import type { Input } from './session';

self.onmessage = async ({ data }: MessageEvent<Input>) => {
  const { segment, index, file, summary } = data;
  try {
    const { format } = file;
    if (format !== 'raw' && format !== 'zstd' && format !== 'bzip2') throw new Error();
    const trip = summary && new TripAccumulator(summary.item, summary.previous);
    const signals = new RecordedSignals();
    const timeline = new TimelineBuilder(index, event => {
      if (!trip) return signals.push(event);
      const signal = tripSignal(event);
      if (signal) trip.push(signal);
    });
    await readDashcamFile(segment, file, stream => decodeLog(stream, format, chunk => timeline.push(chunk)));
    const base = timeline.finish();
    if (trip) {
      self.postMessage(trip.finish(base) ?? null);
      return;
    }
    const samples = signals.finish(base);
    self.postMessage({ ...base, samples, events: indexEvents(samples) });
  } catch {
    // A corrupt or incomplete stream must not publish a partial timeline.
    self.postMessage(null);
  }
};
