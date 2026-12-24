import { createSignal } from 'solid-js';
import { readWebMock } from '@/shared/lib';
import { summarizeTransfer } from './model';
import { loadLogs, logsSnapshot } from './store';
import type { LogTransferRequest } from './types';

// Local simulator for upload/start, upload/job and upload/cancel. No network transport.
export interface TransferJob extends LogTransferRequest {
  id: string;
  status: 'running' | 'done' | 'failed' | 'canceled';
  phase: 'queued' | 'preparing' | 'uploading' | 'notifying' | 'complete' | 'failed' | 'canceled';
  progress: number;
  step_current: number;
  step_total: number;
  files: number;
  created_at: number;
}

const key = 'cw-demo-log-jobs-v1';
const keepFinished = 12;
const [transferJobs, setJobs] = createSignal<readonly TransferJob[]>([]);
export { transferJobs };
let initialized = false;
let timer: number | undefined;

function commit(jobs: readonly TransferJob[]) {
  let finished = 0;
  const current = jobs.filter((job) => job.status === 'running' || ++finished <= keepFinished);
  setJobs(current);
  try { sessionStorage.setItem(key, JSON.stringify(current)); } catch { /* In-memory only. */ }
  // The render signal may still expose the last committed state inside an event batch.
  // Decide whether to start the clock using the new queue, including the first retry.
  if (current.some((job) => job.status === 'running')) schedule();
}

// Match the server's single active uploader. Additional requests wait locally, oldest first.
function schedule() {
  if (timer !== undefined) return;
  timer = window.setTimeout(() => {
    timer = undefined;
    const jobs = transferJobs();
    const active = [...jobs].reverse().find((job) => job.status === 'running');
    if (!active) return;
    const next = advance(active);
    commit(jobs.map((job) => job === active ? next : job));
  }, 320);
}

function advance(job: TransferJob): TransferJob {
  if (job.phase === 'queued') return { ...job, phase: 'preparing', progress: 8 };
  if (readWebMock().failLogs || !summarizeTransfer(logsSnapshot(), job)) {
    return { ...job, phase: 'failed', status: 'failed' };
  }
  if (job.phase === 'notifying') return { ...job, status: 'done', phase: 'complete', progress: 100 };
  if (job.progress >= 97) return { ...job, phase: 'notifying', progress: 98 };
  const progress = Math.min(97, job.progress + Math.max(3, Math.ceil(89 / Math.max(6, job.files))));
  const step_current = Math.floor(job.step_total * (progress - 8) / 89);
  return { ...job, phase: 'uploading', progress, step_current };
}

function savedJobs(): unknown[] {
  try {
    const saved = JSON.parse(sessionStorage.getItem(key) ?? '[]');
    return Array.isArray(saved) ? saved : [];
  } catch {
    return [];
  }
}

// The tab may reload on Drive or Settings. Only pending transfers need the catalog at startup.
if (typeof window !== 'undefined' && savedJobs().some(job =>
  job && typeof job === 'object' && 'status' in job && job.status === 'running')) {
  void loadLogs().then(resumeTransfers);
}

export function resumeTransfers() {
  if (initialized || !logsSnapshot()) return;
  initialized = true;
  const valid = savedJobs().filter((value): value is TransferJob => {
    if (!value || typeof value !== 'object') return false;
    const job = value as Partial<TransferJob>;
    if (typeof job.id !== 'string' ||
      !Array.isArray(job.segments) || typeof job.includeAllFiles !== 'boolean' ||
      job.step_total !== job.segments.length || !Number.isInteger(job.step_current) ||
      !Number.isInteger(job.files) || !Number.isFinite(job.progress) || !Number.isFinite(job.created_at) ||
      !job.phase || !['queued', 'preparing', 'uploading', 'notifying', 'complete', 'failed', 'canceled'].includes(job.phase) ||
      !job.status || !['running', 'done', 'failed', 'canceled'].includes(job.status)) return false;
    return !!summarizeTransfer(logsSnapshot(), { segments: job.segments, includeAllFiles: job.includeAllFiles });
  });
  commit(valid);
}

export function enqueueTransfer(request: LogTransferRequest) {
  resumeTransfers();
  const segments = [...new Set(request.segments)];
  const summary = summarizeTransfer(logsSnapshot(), request);
  if (!summary) return false;
  const now = Date.now();
  const job: TransferJob = {
    id: now.toString(36) + '-' + transferJobs().length,
    segments, includeAllFiles: request.includeAllFiles, created_at: now / 1000,
    status: 'running', phase: 'queued', progress: 0,
    step_current: 0, step_total: segments.length, files: summary.files,
  };
  commit([job, ...transferJobs()]);
  return true;
}

export function cancelTransfer(id: string) {
  commit(transferJobs().map((job) => job.id === id && job.status === 'running'
    ? { ...job, status: 'canceled', phase: 'canceled' } : job));
}

export function retryTransfer(id: string) {
  const job = transferJobs().find((item) => item.id === id);
  if (!job || !['failed', 'canceled'].includes(job.status)) return;
  const summary = summarizeTransfer(logsSnapshot(), job);
  if (!summary) return;
  commit([{
    ...job, created_at: Date.now() / 1000, phase: 'queued', status: 'running', progress: 0, step_current: 0,
  }, ...transferJobs().filter((item) => item !== job)]);
}
