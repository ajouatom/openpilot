import { readDashcamFile } from '@carrot/protocol';
import { decodeLog } from './decompress';
import { TimelineBuilder } from './timeline';
import { RecordedSignals } from './signals';
import { indexEvents } from './events';
import type { Input } from './session';

self.onmessage = async ({ data }: MessageEvent<Input>) => {
  const { segment, index, file } = data;
  try {
    const { format } = file;
    if (format !== 'raw' && format !== 'zstd' && format !== 'bzip2') throw new Error();
    const signals = new RecordedSignals();
    const timeline = new TimelineBuilder(index, event => signals.push(event));
    await readDashcamFile(segment, file, stream => decodeLog(stream, format, chunk => timeline.push(chunk)));
    const base = timeline.finish();
    const samples = signals.finish(base);
    self.postMessage({ ...base, samples, events: indexEvents(samples) });
  } catch {
    // A corrupt or incomplete stream must not publish a partial timeline.
    self.postMessage(null);
  }
};
