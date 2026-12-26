function pad2(value: number): string {
  return String(value).padStart(2, '0');
}

function validDate(epochSeconds: number): Date | null {
  const epoch = Number(epochSeconds || 0);
  if (!Number.isFinite(epoch) || epoch <= 0) return null;
  const date = new Date(epoch * 1000);
  return Number.isFinite(date.getTime()) ? date : null;
}

/** Recorder route title rule from the 7000 catalog: strip leading zeroes, keep the id if empty. */
export function routeTitle(route: string): string {
  const value = String(route || '').trim();
  return value.replace(/^0+/, '') || value;
}

/** Last `--` token is the recorder's numeric segment index. */
export function segmentIndex(folder: string): number {
  const parts = String(folder || '').split('--');
  const parsed = Number.parseInt(parts[parts.length - 1] ?? '', 10);
  return Number.isFinite(parsed) ? parsed : 0;
}

export function formatClock(epochSeconds: number): string {
  const date = validDate(epochSeconds);
  return date ? `${pad2(date.getHours())}:${pad2(date.getMinutes())}` : '';
}

export function formatLocalDateTime(epochSeconds: number): string {
  const date = validDate(epochSeconds);
  if (!date) return '-';
  return `${date.getFullYear()}-${pad2(date.getMonth() + 1)}-${pad2(date.getDate())} ${pad2(date.getHours())}:${pad2(date.getMinutes())}`;
}

/** Legacy dashcam time range format: `YYYY.MM.DD HH:MM:SS – HH:MM:SS`. */
export function formatDashcamTimeRange(startEpoch: number, endEpoch: number): string {
  const start = validDate(startEpoch);
  const end = validDate(endEpoch);
  if (!start || !end) return '';
  const startDate = `${start.getFullYear()}.${pad2(start.getMonth() + 1)}.${pad2(start.getDate())}`;
  const endDate = `${end.getFullYear()}.${pad2(end.getMonth() + 1)}.${pad2(end.getDate())}`;
  const startTime = `${pad2(start.getHours())}:${pad2(start.getMinutes())}:${pad2(start.getSeconds())}`;
  const endTime = `${pad2(end.getHours())}:${pad2(end.getMinutes())}:${pad2(end.getSeconds())}`;
  return startDate === endDate
    ? `${startDate} ${startTime} – ${endTime}`
    : `${startDate} ${startTime} – ${endDate} ${endTime}`;
}

/** Legacy `formatLogBytes` rule (1024-based, one decimal above bytes). */
export function formatLogBytes(bytes: number): string {
  const n = Number(bytes) || 0;
  if (n < 1024) return `${n} B`;
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
  if (n < 1024 * 1024 * 1024) return `${(n / (1024 * 1024)).toFixed(1)} MB`;
  return `${(n / (1024 * 1024 * 1024)).toFixed(1)} GB`;
}

/** Legacy screenrecord duration rule: `m:ss` or `h:mm:ss`. */
export function formatScreenDuration(seconds: number): string {
  const total = Math.max(0, Math.round(Number(seconds) || 0));
  const hours = Math.floor(total / 3600);
  const minutes = Math.floor((total % 3600) / 60);
  const secs = total % 60;
  return hours > 0 ? `${hours}:${pad2(minutes)}:${pad2(secs)}` : `${minutes}:${pad2(secs)}`;
}
