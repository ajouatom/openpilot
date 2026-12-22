import { apiJson, dashcamDownloadUrl, HttpError, type DashcamDownloadPreview, type DashcamFile } from '@carrot/protocol';

export type DownloadSelection = {
  route: string; revision: string; count: number; all: boolean; ids: readonly string[];
};

type Kind = DashcamFile['kind'];
export const defaults: readonly Kind[] = ['front', 'wide', 'rlog'];
export const individual: readonly Kind[] = [...defaults, 'driver', 'video', 'qlog'];

function query({ revision, all, ids }: DownloadSelection) {
  return { revision, all, ...(ids.length ? { ids: ids.join(',') } : {}) };
}

export async function previewDownload(selection: DownloadSelection, signal: AbortSignal): Promise<DashcamDownloadPreview> {
  const data = await apiJson('get', '/api/v1/logs/routes/{route}/download/preview', {
    path: { route: selection.route }, query: query(selection), signal,
  });
  if (data?.selected !== selection.count || typeof data.stamp !== 'string' || !data.stamp
    || !Array.isArray(data.options) || data.options.length !== individual.length) throw new HttpError('invalid');
  for (const kind of individual) {
    const option = data.options.find(item => item?.kind === kind);
    if (!option || !Number.isSafeInteger(option.files) || option.files < 0
      || !Number.isSafeInteger(option.bytes) || option.bytes < 0
      || !Array.isArray(option.missing) || option.files + option.missing.length !== selection.count
      || option.missing.some(index => !Number.isSafeInteger(index) || index < 0)) throw new HttpError('invalid');
  }
  return data;
}

export function downloadUrl(selection: DownloadSelection, stamp: string, kinds: readonly Kind[]) {
  return dashcamDownloadUrl(selection.route, { ...query(selection), stamp, kinds: kinds.join(',') });
}
