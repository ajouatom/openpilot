import { apiJson, HttpError, readJobs, type Job, type UploadSelection } from '@carrot/protocol';
import type { SegmentSelection } from '../snapshot';

export type UploadSource = SegmentSelection | { recent: number };

const count = (n: number) => Number.isSafeInteger(n) && n >= 0;
/** The template and people name a server by its host. */
export function host(target: string): string {
  // Some device browsers support URL but lack the newer static canParse method.
  try {
    return new URL(target).host || target;
  } catch {
    return target;
  }
}
const text = (value: string) => typeof value === 'string' && value.trim().length > 0;
const key = () => Array.from(crypto.getRandomValues(new Uint8Array(8)), byte => byte.toString(16).padStart(2, '0')).join('');

function receipt(data: Job, expectedId?: string) {
  const job = readJobs({ jobs: [data] })?.jobs[0];
  if (job?.kind !== 'log_upload' || (expectedId && job.job_id !== expectedId)) throw new HttpError('invalid');
  return job;
}

export async function previewUpload(source: UploadSource, include_all: boolean, signal: AbortSignal) {
  const selection: UploadSelection = 'recent' in source
    ? { recent: source.recent, include_all }
    : { route: source.route, revision: source.revision, all: source.all, ids: [...source.ids], include_all };
  const data = await apiJson('post', '/api/v1/logs/upload/preview', { body: selection, signal });
  const requested = 'recent' in source ? source.recent : source.count;
  if (!text(data?.stamp) || !text(data.target) || !Array.isArray(data.segments)
    || data.segments.length > requested || data.segments.some(item =>
      !text(item?.segment) || !count(item.files) || !count(item.bytes))
    || new Set(data.segments.map(item => item.segment)).size !== data.segments.length) throw new HttpError('invalid');
  if ('route' in source) {
    const ids = new Set(source.ids);
    const prefix = source.route + '--';
    for (const { segment } of data.segments) {
      const suffix = segment.slice(prefix.length);
      if (!segment.startsWith(prefix) || !/^\d+$/.test(suffix) || ids.has(suffix) === source.all)
        throw new HttpError('invalid');
    }
  }
  const segments = data.segments.filter(item => item.files > 0);
  const files = segments.reduce((sum, item) => sum + item.files, 0);
  const bytes = segments.reduce((sum, item) => sum + item.bytes, 0);
  if (!count(files) || !count(bytes)) throw new HttpError('invalid');
  return { selection, stamp: data.stamp, target: data.target, segments, files, bytes, requested };
}

export type UploadPlan = Awaited<ReturnType<typeof previewUpload>>;

export async function startUpload({ selection, stamp }: UploadPlan) {
  return receipt(await apiJson('post', '/api/v1/logs/upload', {
    body: { selection, stamp, key: key() }, expectedStatus: 202,
  }));
}

export async function readUpload(job_id: string, signal: AbortSignal) {
  const data = await apiJson('get', '/api/v1/logs/upload/{job_id}', { path: { job_id }, signal });
  receipt(data?.job, job_id);
  if (!count(data.bytes) || !count(data.total_bytes) || !text(data.target) || typeof data.retryable !== 'boolean'
    || (data.bytes_per_second != null && !count(data.bytes_per_second))
    || (data.completed !== undefined && typeof data.completed !== 'boolean')
    || (data.notified !== undefined && typeof data.notified !== 'boolean')
    || (data.share_text != null && !text(data.share_text))
    || !Array.isArray(data.failed) || !data.failed.every(text)) throw new HttpError('invalid');
  return data;
}

export async function retryUpload(job_id: string) {
  return receipt(await apiJson('post', '/api/v1/logs/upload/{job_id}/retry', {
    path: { job_id }, body: { key: key() }, expectedStatus: 202,
  }));
}

export async function cancelUpload(job_id: string) {
  const job = receipt(await apiJson('post', '/api/v1/jobs/{job_id}/cancel', {
    path: { job_id }, expectedStatus: 202,
  }), job_id);
  if (job.status !== 'cancel_requested') throw new HttpError('invalid');
}
