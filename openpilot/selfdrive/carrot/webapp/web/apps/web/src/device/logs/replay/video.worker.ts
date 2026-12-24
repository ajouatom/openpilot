import { readDashcamFile, readRecordingTs } from '@carrot/protocol';
import { Transmuxer } from 'mux.js/lib/mp4/transmuxer.js';
import type { VideoInput } from './session';

// One bounded TS file. Preserve H.264 packets and change the container
// only. A network chunk boundary need not coincide with a keyframe.
const maxBytes = 64 * 1024 * 1024;
async function remux(stream: ReadableStream<Uint8Array>) {
  const mux = new Transmuxer({ remux: true, keepOriginalTimestamps: false });
  const parts: BlobPart[] = [];
  let received = 0;
  mux.on('data', part => {
    if (part.type === 'audio' || !part.data.byteLength) return;
    if (!parts.length) parts.push(part.initSegment.slice());
    parts.push(part.data.slice());
  });
  const reader = stream.getReader();
  try {
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      received += value.byteLength;
      if (received > maxBytes) throw new RangeError();
      mux.push(value);
    }
    mux.flush();
    if (!parts.length) throw new Error();
    return new Blob(parts, { type: 'video/mp4' });
  } finally {
    reader.releaseLock();
    mux.dispose();
  }
}

self.onmessage = async ({ data }: MessageEvent<VideoInput>) => {
  try {
    if ('id' in data) {
      if (data.size > maxBytes) throw new RangeError();
      self.postMessage(await readRecordingTs(data.id, data.size, remux));
      return;
    }
    if (data.file.format !== 'mpegts' || data.file.size > maxBytes) throw new RangeError();
    self.postMessage(await readDashcamFile(data.segment, data.file, remux));
  } catch {
    self.postMessage(null);
  }
};
