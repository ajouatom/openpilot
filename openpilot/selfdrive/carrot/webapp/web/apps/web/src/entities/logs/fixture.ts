import { localEpoch, recordingFixtures } from '@/shared/lib/recording-fixtures';
import { formatLocalDateTime } from './format';
import type {
  LogDashcamRecord,
  LogFileInfo,
  LogScreenRecord,
  LogsSnapshot,
} from './types';

// Local screen captures of the workspace replay demo. No vehicle recordings.
import graphsVideo from './media/graphs.mp4';
import graphsPoster from './media/graphs.png';
import leadVideo from './media/lead.mp4';
import leadPoster from './media/lead.png';

// Original synthetic footage. Only the URLs are bundled, video is fetched on play.
const clips = import.meta.glob<string>('./media/road-*.mp4', { eager: true, import: 'default' });
const posters = import.meta.glob<string>('./media/road-*.jpg', { eager: true, import: 'default' });

// Sample file names only. No real vehicle files or size claims in this preview.
const sampleFiles = ['qcamera.ts', 'rlog.zst', 'ecamera.hevc', 'fcamera.hevc'];

function buildRoute({ route, segments: source }: typeof recordingFixtures[number]): LogDashcamRecord {
  const segments = source.map((segment) => ({
    ...segment,
    videoId: segment.replaySegmentId,
    videoUrl: clips['./media/road-' + segment.mediaId + '.mp4'],
    thumbnailUrl: posters['./media/road-' + segment.mediaId + '.jpg'],
    folder: [route, segment.index].join('--'),
    files: sampleFiles,
  }));
  const first = segments[0];
  const last = segments[segments.length - 1];
  return {
    kind: 'dashcam',
    id: route,
    route,
    segmentFolders: segments.map((segment) => segment.folder),
    segments,
    routeStartEpoch: first?.startEpoch ?? 0,
    routeEndEpoch: last?.endEpoch ?? 0,
  };
}

function buildScreenRecord(input: {
  id: string;
  name: string;
  videoUrl: string;
  thumbnailUrl: string;
  startEpoch: number;
  durationSeconds: number;
  sizeBytes: number;
  width: number;
  height: number;
  fps: number;
  frameCount: number;
  codec: string;
  ext: string;
}): LogScreenRecord {
  const ext = input.ext.toLowerCase();
  const startLabel = formatLocalDateTime(input.startEpoch);
  const modifiedEpoch = input.startEpoch + input.durationSeconds;
  const fileInfo: LogFileInfo = {
    durationSeconds: input.durationSeconds,
    sizeBytes: input.sizeBytes,
    width: input.width,
    height: input.height,
    frameCount: input.frameCount,
    fps: input.fps,
    codec: input.codec,
    ext,
    startLabel,
  };
  return {
    kind: 'screen',
    id: input.id,
    name: input.name,
    videoUrl: input.videoUrl,
    thumbnailUrl: input.thumbnailUrl,
    sizeBytes: input.sizeBytes,
    startEpoch: input.startEpoch,
    modifiedEpoch,
    modifiedLabel: formatLocalDateTime(modifiedEpoch),
    startLabel,
    ext,
    fileInfo,
  };
}

const screenNewest = buildScreenRecord({
  id: '3f6c0d9a7e2b4c1f8a5d6e70',
  name: '20261219-075500.mp4',
  startEpoch: localEpoch(2026, 11, 19, 7, 55, 0),
  durationSeconds: 42,
  videoUrl: graphsVideo,
  thumbnailUrl: graphsPoster,
  sizeBytes: 321_642,
  width: 1280,
  height: 720,
  fps: 30,
  frameCount: 1260,
  codec: 'H.264',
  ext: 'mp4',
});

const screenOlder = buildScreenRecord({
  id: 'b84e1f2a9c7d6035a1e8f4c2',
  name: '20261218-211000.mp4',
  startEpoch: localEpoch(2026, 11, 18, 21, 10, 0),
  durationSeconds: 75,
  videoUrl: leadVideo,
  thumbnailUrl: leadPoster,
  sizeBytes: 605_093,
  width: 1920,
  height: 1080,
  fps: 30,
  frameCount: 2250,
  codec: 'H.264',
  ext: 'mp4',
});

const olderRecordings = Array.from({ length: 6 }, (_, index): LogScreenRecord => {
  const sample = index % 2 ? screenOlder : screenNewest;
  const date = new Date(sample.startEpoch * 1000);
  date.setDate(17 - index);
  const startEpoch = date.getTime() / 1000;
  const startLabel = formatLocalDateTime(startEpoch);
  const name = startLabel.replace(/[-:]/g, '').replace(' ', '-') + '00.' + sample.ext;
  return {
    ...sample,
    id: (index + 1).toString(16).padStart(24, '0'),
    startEpoch, startLabel, name,
    modifiedEpoch: startEpoch + (sample.modifiedEpoch - sample.startEpoch),
    modifiedLabel: formatLocalDateTime(startEpoch + (sample.modifiedEpoch - sample.startEpoch)),
    fileInfo: sample.fileInfo && { ...sample.fileInfo, startLabel },
  };
});

/**
 * Rule-shaped Logs snapshot behind the fixture gateway. Colours and layout are
 * real UI; route folders, 60-second segment folders and timestamp-prefixed
 * screen recordings follow the 7000 catalog rules until the real API adapter
 * replaces the gateway. Recorded duration labels match their file metadata.
 */
export const LOGS_FIXTURE: LogsSnapshot = {
  records: [...recordingFixtures.map(buildRoute), screenNewest, screenOlder, ...olderRecordings],
};
