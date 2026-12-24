// Public API of the logs entity (explicit named exports only).
export { default as sampleRoadVideo } from './media/road-1.mp4';
export { default as sampleRoadPoster } from './media/road-1.jpg';
export { logsGateway } from './api';
export type { LogsGateway } from './api';
export {
  formatClock,
  formatDashcamTimeRange,
  formatLocalDateTime,
  formatLogBytes,
  formatScreenDuration,
  routeTitle,
  segmentIndex,
} from './format';
export {
  filterLogs,
  playbackQueue,
  findLog,
  normalizeLogsFilter,
  normalizeLogsSort,
  recentSegments,
  catalogPage,
  RECENT_LIMITS,
  CATALOG_PAGE_SIZE,
  sortLogs,
  summarizeTransfer,
  DEFAULT_UPLOAD_KINDS,
} from './model';
export { loadLogs, logsSnapshot, logsStatus, reloadLogs } from './store';
export {
  deleteRecording, deletedRecordings, restoreRecordings, recentSegment, markRecentSegment,
  newestSegmentFirst, toggleSegmentSort,
} from './catalog';
export {
  enqueueTransfer, cancelTransfer, retryTransfer, transferJobs, resumeTransfers,
} from './jobs';
export type { TransferJob } from './jobs';
export { FILE_KINDS, DOWNLOAD_KINDS, sampleName, planDownload, downloadFiles } from './downloads';
export type { ArtifactKind } from './downloads';
export type {
  LogDashcamRecord,
  LogFileInfo,
  LogKind,
  LogRecord,
  LogClip,
  LogScreenRecord,
  LogsFilter,
  LogsSnapshot,
  LogsSort,
  LogsStatus,
  LogSegment,
  LogTransferRequest,
} from './types';
