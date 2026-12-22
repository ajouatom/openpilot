import { readDashcamFile } from '@carrot/protocol';
import { decodeLog } from './decompress';
import { TimelineBuilder } from './timeline';
import type { Input } from './session';

self.onmessage = async ({ data }: MessageEvent<Input>) => {
  const { segment, index, file } = data;
  try {
    const { format } = file;
    if (format !== 'raw' && format !== 'zstd' && format !== 'bzip2') throw new Error();
    const timeline = new TimelineBuilder(index);
    await readDashcamFile(segment, file, stream => decodeLog(stream, format, chunk => timeline.push(chunk)));
    self.postMessage(timeline.finish());
  } catch {
    // A corrupt or incomplete stream must not publish a partial timeline.
    self.postMessage(null);
  }
};
