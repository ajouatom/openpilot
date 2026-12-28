import { changeLegacy, LegacyError, readLegacy } from '../../legacy.ts';

/** The installed web keeps its running job under this name too. */
const jobKey = 'carrot_dashcam_upload_job_id';

export type DriveJob = {
  id: string; status: 'running' | 'done' | 'failed' | 'canceled'; done: boolean; cancel_requested: boolean; includeAllFiles: boolean;
  phase: 'queued' | 'preparing' | 'uploading' | 'notifying' | 'canceling' | 'complete' | 'canceled' | 'failed';
  created_at: number; step_total: number; step_current: number;
  bytes_current: number; bytes_total: number; bytes_per_second: number; error: string | null;
  result: { uploaded?: number; shareText?: string; results?: { segment: string; ok: boolean; error?: string }[] } | null;
};

export const driveJobId = () => { try { return localStorage.getItem(jobKey) || undefined; } catch { return undefined; } };
function remember(id: string) { try { localStorage.setItem(jobKey, id); } catch { /* This page only. */ } }
export function forgetDriveJob(id: string) {
  if (driveJobId() === id) try { localStorage.removeItem(jobKey); } catch { /* Nothing was kept. */ }
}

/** Whether the device holds the owner's Google Drive credentials. They never reach the web. */
export async function driveConfigured(signal: AbortSignal) {
  return (await readLegacy<{ configured?: boolean }>('/api/dashcam/upload/drive', signal)).configured === true;
}

/** Starts a job, or returns the one that runs already: the device sends one selection at a time. */
export async function startDrive(segments: string[], includeAllFiles: boolean): Promise<string> {
  let id: unknown;
  try {
    id = (await changeLegacy<{ job_id: string }>('/api/dashcam/upload/start', { segments, includeAllFiles, target: 'drive' })).job_id;
  } catch (error) {
    if (!(error instanceof LegacyError)) throw error;
    id = (error.answer as { job_id?: unknown } | undefined)?.job_id;
    if (typeof id !== 'string' || !id) throw error;
  }
  if (typeof id !== 'string' || !id) throw new LegacyError('off');
  remember(id);
  return id;
}

export const readDriveJob = (id: string, signal: AbortSignal) =>
  readLegacy<DriveJob>('/api/dashcam/upload/job?id=' + encodeURIComponent(id), signal);
export const cancelDriveJob = (id: string) => changeLegacy('/api/dashcam/upload/cancel', { id });

export function drivePercent({ status, bytes_current, bytes_total }: DriveJob) {
  if (status === 'done') return 100;
  return bytes_total ? Math.min(99, Math.floor(bytes_current / bytes_total * 100)) : 0;
}
