export type LogKind = 'dashcam' | 'screen';

export type LogsFilter = LogKind;

export type LogsSort = 'newest' | 'oldest';

export type LogsStatus = 'idle' | 'loading' | 'ready' | 'error';

/** Matches both 7000 upload/summary and upload/start. The server chooses the destination. */
export interface LogTransferRequest {
  segments: readonly string[];
  includeAllFiles: boolean;
}

/** One 60-second recorder segment under a route. */
export interface LogSegment {
  /** Full realdata folder name: `<route>--<segment index>`. */
  folder: string;
  /** Local manifest for the transfer preview in the fixture gateway. */
  files: readonly string[];
  index: number;
  startEpoch: number;
  endEpoch: number;
  videoId: string;
  videoUrl: string;
  replaySegmentId?: string;
  thumbnailUrl?: string;
}

/** Metadata returned by the screenrecord video info probe (7 legacy rows plus extension). */
export interface LogFileInfo {
  durationSeconds: number;
  sizeBytes: number;
  width: number;
  height: number;
  frameCount: number;
  fps: number;
  codec: string;
  ext: string;
  startLabel: string;
}

export interface LogDashcamRecord {
  kind: 'dashcam';
  /** Route identifier used in folder names and API paths. */
  id: string;
  route: string;
  segmentFolders: readonly string[];
  segments: readonly LogSegment[];
  previewUrl?: string;
  routeStartEpoch: number;
  routeEndEpoch: number;
}

export interface LogScreenRecord {
  kind: 'screen';
  /** 24-hex id matching the screenrecord catalog file_id rule. */
  id: string;
  /** Original filename (`YYYYMMDD-HHMMSS.ext`) shown as the row title. */
  name: string;
  sizeBytes: number;
  startEpoch: number;
  modifiedEpoch: number;
  modifiedLabel: string;
  videoUrl: string;
  thumbnailUrl?: string;
  startLabel: string;
  ext: string;
  fileInfo?: LogFileInfo;
}

/** Media playback is independent of the optional analysis data. */
export interface LogClip {
  id: string;
  segmentFolder?: string;
  name: string;
  url: string;
  poster?: string;
  startEpoch: number;
  replaySegmentId?: string;
}

export type LogRecord = LogDashcamRecord | LogScreenRecord;

export interface LogsSnapshot {
  /** Records are stored newest first; the UI can reverse them for oldest-first sorting. */
  records: readonly LogRecord[];
}
