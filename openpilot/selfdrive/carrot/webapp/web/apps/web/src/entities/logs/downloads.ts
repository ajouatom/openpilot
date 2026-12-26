import type { LogSegment } from './types';

export const DOWNLOAD_KINDS = ['road', 'wide', 'rlog'] as const;
export const FILE_KINDS = [...DOWNLOAD_KINDS, 'driver', 'qcamera', 'qlog'] as const;
export type ArtifactKind = typeof FILE_KINDS[number];

// A POSIX ustar member with a short, catalog-derived ASCII path. Keep the original
// Blob parts so repeated sample media never need one contiguous browser allocation.
function appendFile(parts: BlobPart[], path: string, data: Blob, epoch: number) {
  if (!/^(?:[a-zA-Z0-9_-]+\/)?[a-zA-Z0-9_-]+(?:\.[a-zA-Z0-9_-]+)+$/.test(path) || path.length > 99) {
    throw new Error('Invalid sample path');
  }
  const header = new Uint8Array(512);
  const encoder = new TextEncoder();
  const write = (position: number, value: string) => header.set(encoder.encode(value), position);
  write(0, path);
  write(100, '0000644\0' + '0000000\0' + '0000000\0');
  write(124, data.size.toString(8).padStart(11, '0'));
  write(136, Math.floor(epoch).toString(8).padStart(11, '0'));
  write(148, '        0');
  write(257, 'ustar\x0000');
  const checksum = header.reduce((sum, byte) => sum + byte, 0);
  write(148, checksum.toString(8).padStart(6, '0') + '\0 ');
  parts.push(header, data, new Uint8Array((512 - data.size % 512) % 512));
}

// The fixture has only front video and replay data. A transfer file name alone
// does not imply that the browser has an actual file to save.
export function sampleName(segment: LogSegment, kind: ArtifactKind) {
  if (kind === 'road' && segment.videoUrl) return 'fcamera.sample.mp4';
  if (kind === 'qcamera' && segment.videoUrl) return 'qcamera.sample.mp4';
  if ((kind === 'rlog' || kind === 'qlog') && segment.replaySegmentId) return kind + '.sample.json';
  return null;
}

export function planDownload(segments: readonly LogSegment[], kinds: readonly ArtifactKind[]) {
  // Work from selected folders, never the interval between the first and last.
  return segments.flatMap(segment => kinds.flatMap(kind => {
    const name = sampleName(segment, kind);
    return name ? [{ segment, kind, name }] : [];
  }));
}

export async function downloadFiles(
  plan: ReturnType<typeof planDownload>,
  signal: AbortSignal,
  loadLog: (id: string, kind: ArtifactKind) => Promise<Blob>,
) {
  if (!plan.length) throw new Error('No matching files');
  const clips = new Map<string, Promise<Blob>>();
  const files = await Promise.all(plan.map(({ segment, kind }) => {
    if (kind === 'rlog' || kind === 'qlog') {
      if (!segment.replaySegmentId) throw new Error('Missing replay data');
      return loadLog(segment.replaySegmentId, kind);
    }
    const pending = clips.get(segment.videoUrl) ?? loadSampleVideo(segment, signal);
    clips.set(segment.videoUrl, pending);
    return pending;
  }));
  signal.throwIfAborted();
  const first = plan[0];
  if (files.length === 1) return { file: files[0], name: first.segment.folder + '-' + first.name };

  const parts: BlobPart[] = [];
  const entries = plan.map(({ segment, kind, name }, index) => {
    const path = segment.folder + '/' + name;
    appendFile(parts, path, files[index], segment.endEpoch);
    return { path, kind, bytes: files[index].size };
  });
  const manifest = new Blob([JSON.stringify({ sample: true, files: entries })]);
  appendFile(parts, 'manifest.json', manifest, first.segment.endEpoch);
  parts.push(new Uint8Array(1024));
  return { file: new Blob(parts, { type: 'application/x-tar' }), name: 'carrot-' + first.segment.folder + '.tar' };
}

async function loadSampleVideo(segment: LogSegment, signal: AbortSignal) {
  const url = new URL(segment.videoUrl, location.href);
  if (url.origin !== location.origin) throw new Error('Expected a bundled clip');
  const response = await fetch(url, { signal, mode: 'same-origin', redirect: 'error' });
  if (!response.ok) throw new Error('Unavailable clip');
  return response.blob();
}
