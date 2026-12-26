import { apiJson, type paths, type PopularDistribution } from '@carrot/protocol';

const read = '/api/v1/settings/popular' satisfies keyof paths;
const refresh = '/api/v1/settings/popular/refresh' satisfies keyof paths;

function valid(entry: PopularDistribution) {
  if (!Number.isSafeInteger(entry?.sample) || entry.sample <= 0 || !Array.isArray(entry.top_values)
    || !entry.top_values.length) return false;
  let remaining = entry.sample;
  return entry.top_values.every(row => {
    if (!Number.isSafeInteger(row?.count) || row.count <= 0) return false;
    remaining -= row.count;
    return remaining >= 0 && (Number.isSafeInteger(row.value) || typeof row.value === 'string');
  });
}

export async function popularValues(name: string, manual: boolean, signal: AbortSignal) {
  const options = { signal, timeoutMs: 10_000 };
  const data = manual ? await apiJson('post', refresh, options) : await apiJson('get', read, options);
  if (!['ready', 'stale', 'no_vehicle', 'unavailable'].includes(data.status)
    || !['disabled', 'not_requested', 'uploaded', 'failed'].includes(data.upload)
    || !Number.isSafeInteger(data.fetched_at) || data.fetched_at < 0
    || !data.popular_values || typeof data.popular_values !== 'object' || Array.isArray(data.popular_values))
    throw new Error('Invalid popular values');
  const available = data.status === 'ready' || data.status === 'stale';
  const entry = available && Object.hasOwn(data.popular_values, name) ? data.popular_values[name] : undefined;
  if (entry !== undefined && !valid(entry)) throw new Error('Invalid distribution');
  return { status: data.status, upload: data.upload, fetchedAt: data.fetched_at, entry };
}
