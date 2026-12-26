import { batchRequest, batchResult } from '../settings/batch';
import {
  apiJson, HttpError, type BackupPreview, type BackupQr, type BackupRestore,
  type PreviousBackup, type SteeringSummary, type paths,
} from '@carrot/protocol';
import { maxBackupSize, readQr, renderQrBlob } from '../../shared/lib/backup-image';

// Android's download handler matches this compatibility path without a query.
export const downloadPath = '/download/params_backup.json';
const valuesPath = '/api/v1/system/backup' satisfies keyof paths;
const qrPath = '/api/v1/system/backup/qr' satisfies keyof paths;
const previewPath = '/api/v1/system/backup/preview' satisfies keyof paths;
const previousPath = '/api/v1/system/backup/previous' satisfies keyof paths;
const restorePath = '/api/v1/system/backup/restore' satisfies keyof paths;
const steeringPath = '/api/v1/system/steering-summary' satisfies keyof paths;
const maxQrCharacters = 4296; // Version 40-L, alphanumeric mode.
const count = (n: number) => Number.isSafeInteger(n) && n >= 0;
const key = (value: unknown) => typeof value === 'string' && value.length > 0;

export async function generateQr(signal: AbortSignal) {
  const qr: BackupQr = await apiJson('get', qrPath, { signal });
  if (!count(qr?.count) || typeof qr.payload !== 'string' || qr.payload.length > maxQrCharacters
    || !/^CQR4:[0-9A-Z $%*+./:-]+:[0-9A-F]{12}$/.test(qr.payload)) throw new Error('Invalid backup QR');
  const blob = await renderQrBlob(qr.payload);
  // WebFiles saves data:image/png URLs. The preview keeps the page's blob-only image policy.
  const download = await new Promise<string>((resolve, reject) => {
    const reader = new FileReader();
    reader.onload = () => typeof reader.result === 'string' ? resolve(reader.result) : reject();
    reader.onerror = () => reject(reader.error);
    reader.readAsDataURL(blob);
  });
  signal.throwIfAborted();
  return { ...qr, blob, download };
}

export async function currentValues(signal: AbortSignal) {
  const values = await apiJson('get', valuesPath, { signal }) as Record<string, unknown>;
  if (!values || typeof values !== 'object' || Array.isArray(values)) throw new Error('Invalid backup values');
  return { text: JSON.stringify(values, null, 2), count: Object.keys(values).length };
}

class InputError extends Error {
  constructor(readonly reason: 'imageError' | 'tooLarge' | 'invalid') {
    super(reason);
  }
}

async function readFile(file: File) {
  if (file.type.startsWith('image/')) {
    try { return await readQr(file); }
    catch { throw new InputError('imageError'); }
  }
  if (file.size > maxBackupSize) throw new InputError('tooLarge');
  try { return new TextDecoder('utf-8', { fatal: true }).decode(await file.arrayBuffer()); }
  catch { throw new InputError('invalid'); }
}

export async function compare(input: string | File, signal: AbortSignal) {
  const payload = typeof input === 'string' ? input : await readFile(input);
  signal.throwIfAborted();
  if (payload.length > maxBackupSize || new TextEncoder().encode(payload).length > maxBackupSize)
    throw new InputError('tooLarge');
  if (!payload.trim()) throw new InputError('invalid');
  // The device checks JSON and CQR1–4 against the same key map, including Brotli on plain HTTP.
  const data: BackupPreview = await apiJson('post', previewPath, { signal, body: { payload } });
  if (!count(data?.same) || !Array.isArray(data.skipped) || !data.skipped.every(key)
    || !Array.isArray(data.changes) || !data.changes.every(row => key(row?.key)
      && (!row.label || [row.label.title?.ko, row.label.title?.zh, row.label.title?.en].every(s => typeof s === 'string'))
      && typeof row.current === 'string' && typeof row.value === 'string')) throw new Error('Invalid backup preview');
  const changed = new Set(data.changes.map(row => row.key));
  if (changed.size !== data.changes.length || data.skipped.some(name => changed.has(name))
    || data.changes.some(row => row.current === row.value)
    || (data.revision !== undefined && !key(data.revision))) throw new Error('Invalid backup changes');
  return { data, payload };
}

export type Preview = Awaited<ReturnType<typeof compare>>;

export async function previousPayload(signal: AbortSignal) {
  const { values }: PreviousBackup = await apiJson('get', previousPath, { signal });
  if (!values || typeof values !== 'object' || Array.isArray(values)
    || !Object.entries(values).every(([name, value]) => key(name) && typeof value === 'string'))
    throw new Error('Invalid previous backup');
  return Object.keys(values).length ? JSON.stringify(values) : undefined;
}

export function restore(body: BackupRestore) {
  return batchResult(apiJson('post', restorePath, { body, ...batchRequest }), body.keys);
}

/** The device pools its recent study files on request. Nothing leaves it on its own. */
export async function steeringSummary(signal: AbortSignal) {
  // Starting the exporter can take several seconds while the device is busy.
  const data: SteeringSummary = await apiJson('post', steeringPath, { signal, timeoutMs: 30_000 });
  if (typeof data?.schema !== 'string' || !Array.isArray(data.totals)) throw new Error('Invalid steering summary');
  return JSON.stringify(data, null, 2);
}

export function steeringFailure(error: unknown): 'permission' | 'empty' | 'offroad' | 'failed' {
  switch (error instanceof HttpError ? error.status : undefined) {
    case 403: return 'permission';
    case 404: return 'empty';
    case 409: return 'offroad';
    default: return 'failed';
  }
}

export function restoreFailure(error: unknown): 'conflict' | 'unknown' {
  return error instanceof HttpError && error.status === 409 ? 'conflict' : 'unknown';
}

export function previewFailure(error: unknown): InputError['reason'] | 'failed' {
  if (error instanceof InputError) return error.reason;
  if (error instanceof HttpError && error.status === 413) return 'tooLarge';
  if (error instanceof HttpError && error.status === 400) return 'invalid';
  return 'failed';
}
