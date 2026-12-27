import type { components, paths } from './schema.ts';
import { forget } from './memory.ts';

type Method = 'get' | 'post' | 'patch' | 'delete';
type Json<T> = { content: { 'application/json': T } };
type Success<T> = { responses: { 200: Json<T> } | { 202: Json<T> } };
type NoContent = { responses: { 200?: never; 204: { content?: never } } };
type ApiRoute<M extends Method> = {
  [P in keyof paths]: paths[P][M] extends Success<unknown> | NoContent ? P : never
}[keyof paths];
type Result<O> = O extends NoContent ? void : O extends Success<infer Data> ? Data : never;
type Options<O> = { signal?: AbortSignal; timeoutMs?: number }
  & (O extends NoContent ? { expectedStatus: 204 }
    : O extends { responses: { 202: Json<unknown> } } ? { expectedStatus: 202 } : { expectedStatus?: 200 })
  & (O extends { parameters: infer Params } ? Omit<Params, 'header' | 'cookie'> : never)
  & (O extends { requestBody: Json<infer Body> } ? { body: Body } : { body?: never });
type Problem = components['schemas']['ApiError'];
type Failure = 'http' | 'invalid' | 'network' | 'cancelled' | 'timeout';
const defaultTimeoutMs = 5000;
const maxProblemBytes = 1024 * 1024;
// The page sends these by itself. They change nothing that a page shows.
const reports: string[] = ['/api/v1/diagnostics/clock', '/api/v1/navi/client-diagnostic'] satisfies (keyof paths)[];

export class HttpError extends Error {
  readonly kind: Failure;
  readonly status: number | undefined;
  readonly problem: Problem | undefined;

  constructor(kind: Failure, status?: number, problem?: Problem) {
    super(kind);
    this.kind = kind;
    this.status = status;
    this.problem = problem;
  }
}

function endpoint(route: keyof paths, params?: RequestOptions['path'], query?: RequestOptions['query']) {
  const path = route.replace(/\{(\w+)\}/g, (_, key: string) => {
    const value = params?.[key];
    if (value == null || value === '' || value === '.' || value === '..') throw new HttpError('invalid');
    return encodeURIComponent(value);
  });
  const url = new URL(path, location.origin);
  for (const [key, value] of Object.entries(query ?? {})) url.searchParams.set(key, String(value));
  return url;
}

export function recordingUrl(id: string, kind: 'thumbnail' | 'video' | 'download') {
  return endpoint(`/api/v1/logs/recordings/{id}/${kind}`, { id }).href;
}

export function dashcamFrameUrl(segment: string, kind: 'thumbnail' | 'preview') {
  const route = kind === 'preview' ? '/api/v1/logs/preview/{segment}' : '/api/v1/logs/thumbnail/{segment}';
  return endpoint(route, { segment }).href;
}

// With "no-referrer", Safari and Firefox send "Origin: null" and the server refuses every change.
export function send(url: URL, method: Method, body?: unknown, signal = AbortSignal.timeout(defaultTimeoutMs)) {
  const response = fetch(url, {
    method: method.toUpperCase(), signal, mode: 'same-origin', credentials: 'omit',
    cache: 'no-store', redirect: 'error', referrerPolicy: 'same-origin',
    ...(body !== undefined && { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
  });
  if (method !== 'get' && !reports.includes(url.pathname)) {
    forget();
    // A read can overtake the change that it does not contain yet.
    void Promise.resolve(response).then(forget, forget);
  }
  return response;
}

// Check the prefix even when split across chunks and never retain more than the limit.
export async function readBytes(response: Response, signal: AbortSignal, limit: number, signature: number[] = []) {
  signal.throwIfAborted();
  if (!response.body) throw new HttpError('invalid', response.status);
  const bytes = new Uint8Array(limit);
  const reader = response.body.getReader();
  const cancel = () => { void reader.cancel().catch(() => {}); };
  signal.addEventListener('abort', cancel, { once: true });
  try {
    let offset = 0;
    while (true) {
      const { value, done } = await reader.read();
      signal.throwIfAborted();
      if (done) return bytes.subarray(0, offset);
      if (value.length > limit - offset) throw new HttpError('invalid', response.status);
      for (let i = 0; i < value.length && offset + i < signature.length; i++)
        if (value[i] !== signature[offset + i]) throw new HttpError('invalid', response.status);
      bytes.set(value, offset);
      offset += value.length;
    }
  } finally {
    signal.removeEventListener('abort', cancel);
    reader.releaseLock();
  }
}

async function checkResponse(response: Response, mime: string | undefined, expectedStatus: number, signal: AbortSignal) {
  const { status } = response;
  if (!response.ok) {
    // A proxy can replace or drop the body. The HTTP status still carries the conflict.
    if (mime === 'application/problem+json') {
      const size = Number(response.headers.get('content-length'));
      const limit = Number.isSafeInteger(size) && size > 0 && !response.headers.has('content-encoding')
        ? Math.min(size, maxProblemBytes) : maxProblemBytes;
      const error = await readBytes(response, signal, limit)
        .then(bytes => JSON.parse(new TextDecoder().decode(bytes))).catch(() => undefined);
      const requestId = response.headers.get('x-request-id');
      if (error?.status === status && typeof error.code === 'string' && typeof error.type === 'string'
        && typeof error.title === 'string' && typeof error.request_id === 'string' && error.request_id
        && (requestId === null || requestId === error.request_id))
        throw new HttpError('http', status, error);
    }
    throw new HttpError('http', status);
  }
  if (status !== expectedStatus) throw new HttpError('invalid', status);
}

type RequestOptions = {
  signal?: AbortSignal; timeoutMs?: number; body?: unknown; expectedStatus?: 200 | 202 | 204;
  path?: Record<string, string | number>; query?: Record<string, string | number | boolean>;
};

type Decoder<T> = (response: Response, mime: string | undefined, signal: AbortSignal) => Promise<T>;

async function request<T>(method: Method, route: keyof paths, options: RequestOptions,
  decode: Decoder<T>) {
  const url = endpoint(route, options.path, options.query);
  return exchange(method, url, options, async (response, mime, signal) => {
    await checkResponse(response, mime, options.expectedStatus ?? 200, signal);
    signal.throwIfAborted();
    return decode(response, mime, signal);
  });
}

/** One request, including body consumption. A missing reply never authorizes replaying a change. */
export async function exchange<T>(method: Method, url: URL,
  options: Pick<RequestOptions, 'signal' | 'timeoutMs' | 'body'>, decode: Decoder<T>) {
  const controller = new AbortController();
  const { signal } = controller;
  const cancel = () => {
    const reason = options.signal?.reason;
    controller.abort(reason instanceof HttpError && reason.kind === 'timeout' ? reason : new HttpError('cancelled'));
  };
  if (options.signal?.aborted) cancel();
  signal.throwIfAborted();
  options.signal?.addEventListener('abort', cancel, { once: true });
  const timer = setTimeout(() => controller.abort(new HttpError('timeout')), options.timeoutMs ?? defaultTimeoutMs);
  let response: Response | undefined;
  try {
    response = await send(url, method, options.body, signal);
    const mime = response.headers.get('content-type')?.split(';')[0]?.trim().toLowerCase();
    signal.throwIfAborted();
    const data = await decode(response, mime, signal);
    signal.throwIfAborted();
    return data;
  } catch (error) {
    void response?.body?.cancel().catch(() => {});
    signal.throwIfAborted();
    if (error instanceof HttpError) throw error;
    throw new HttpError(error instanceof SyntaxError ? 'invalid' : 'network');
  } finally {
    clearTimeout(timer);
    options.signal?.removeEventListener('abort', cancel);
  }
}

export function apiJson<M extends Method, P extends ApiRoute<M>>(
  method: M, route: P, options: Options<paths[P][M]>,
): Promise<Result<paths[P][M]>>;
export function apiJson(method: Method, route: keyof paths, options: RequestOptions) {
  return request(method, route, options, async (response, mime) => {
    if (response.status === 204) return;
    if (mime !== 'application/json') throw new HttpError('invalid', response.status);
    return response.json();
  });
}

const fileRoute = '/api/v1/logs/segments/{segment}/sources/{kind}';
type FilePath = paths[typeof fileRoute]['get']['parameters']['path'];
type DashcamFile = components['schemas']['DashcamFile'];

const downloadRoute = '/api/v1/logs/routes/{route}/download';
type DownloadQuery = paths[typeof downloadRoute]['get']['parameters']['query'];

/** Let the browser stream the attachment to disk, outside the JSON request lifetime. */
export function dashcamDownloadUrl(route: string, query: DownloadQuery) {
  return endpoint(downloadRoute, { route }, query).href;
}

export function dashcamFileUrl(segment: string, kind: FilePath['kind']) {
  return endpoint(fileRoute, { segment, kind }).href;
}

const videoRoute = '/api/v1/logs/segments/{segment}/video';

export function dashcamVideoUrl(segment: string) {
  return endpoint(videoRoute, { segment }).href;
}

/** The first answer waits for the container change. A media element cannot tell that wait from a broken file. */
export function prepareDashcamVideo(segment: string, signal: AbortSignal) {
  return request('get', videoRoute, { path: { segment }, signal, timeoutMs: 60_000 }, async (response, mime) => {
    if (mime !== 'video/mp4' || !Number(response.headers.get('content-length'))) throw new HttpError('invalid', response.status);
    await response.body?.cancel();
    return dashcamVideoUrl(segment);
  });
}

/** Stream into a consumer within the request lifetime, never buffer an entire log in apiBlob. */
export function readDashcamFile<T>(segment: string, file: DashcamFile, consume: (stream: ReadableStream<Uint8Array>) => Promise<T>) {
  const expected = file.format === 'mpegts' ? 'video/mp2t' : file.format === 'mp4' ? 'video/mp4'
    : file.format === 'hevc' ? 'video/h265' : 'application/octet-stream';
  return request('get', fileRoute, { path: { segment, kind: file.kind }, timeoutMs: 90_000 }, streamFile(expected, file.size, consume));
}

export function readRecordingTs<T>(id: string, size: number, consume: (stream: ReadableStream<Uint8Array>) => Promise<T>) {
  return request('get', '/api/v1/logs/recordings/{id}/video', { path: { id }, timeoutMs: 90_000 }, streamFile('video/mp2t', size, consume));
}

function streamFile<T>(expected: string, size: number, consume: (stream: ReadableStream<Uint8Array>) => Promise<T>): Decoder<T> {
  return async (response, mime) => {
    if (!response.body || mime !== expected || response.headers.get('content-length') !== String(size))
      throw new HttpError('invalid', response.status);
    return consume(response.body);
  };
}

type BinaryRoute = {
  [P in keyof paths]: P extends typeof fileRoute | typeof downloadRoute | typeof videoRoute | '/api/v1/logs/preview/{segment}' | `/api/v1/logs/recordings/{id}/${'video' | 'download'}` ? never :
    paths[P]['get'] extends { responses: { 200: { content: Record<string, Blob> } } } ? P : never
}[keyof paths];
const png = { mime: 'image/png' as const, signature: [137, 80, 78, 71, 13, 10, 26, 10] };
const jpeg = { mime: 'image/jpeg' as const, signature: [255, 216, 255], maxBytes: 512 * 1024 };
const downloads = {
  '/api/v1/logs/thumbnail/{segment}': jpeg,
  '/api/v1/logs/recordings/{id}/thumbnail': jpeg,
  '/api/v1/drive/sound/{asset}': { mime: 'audio/wav', signature: [82, 73, 70, 70], maxBytes: 1024 * 1024 },
  '/api/v1/diagnostics/tmux/download': { mime: 'application/octet-stream', signature: [], maxBytes: 256 * 1024 },
  '/api/v1/device/guide/{page}': { ...png, maxBytes: 4 * 1024 * 1024 },
  '/api/v1/navigation/map.png': { ...png, maxBytes: 1024 * 1024 },
} satisfies {
  [P in BinaryRoute]: { mime: keyof paths[P]['get']['responses'][200]['content']; maxBytes: number; signature: number[] }
};

export function apiBlob<P extends BinaryRoute>(route: P, options: Options<paths[P]['get']>): Promise<Blob> {
  return request('get', route, options, (response, mime, signal) => readBlob(response, mime, signal, downloads[route]));
}

export async function readBlob(response: Response, mime: string | undefined, signal: AbortSignal,
  format: { mime: string; maxBytes: number; signature: number[]; trailer?: number[] }): Promise<Blob> {
  const declared = response.headers.get('content-length');
  const length = Number(declared);
  const { signature, trailer = [] } = format;
  if (mime !== format.mime || !declared || !/^\d+$/.test(declared)
    || length < signature.length + trailer.length || length > format.maxBytes) throw new HttpError('invalid', response.status);
  const bytes = await readBytes(response, signal, length, signature);
  if (bytes.length !== length || trailer.some((byte, i) => byte !== bytes[length - trailer.length + i]))
    throw new HttpError('invalid', response.status);
  return new Blob([bytes], { type: mime });
}

export async function readSavedTmux(signal: AbortSignal): Promise<string> {
  const blob = await apiBlob('/api/v1/diagnostics/tmux/download', { signal });
  const data = await blob.arrayBuffer();
  signal.throwIfAborted();
  try {
    const text = new TextDecoder('utf-8', { fatal: true, ignoreBOM: true }).decode(data);
    if (text.trim()) return text;
  } catch {
    // A malformed file must not be downloaded as replacement characters.
  }
  throw new HttpError('invalid');
}

export async function guidePageBlob(page: number, signal: AbortSignal): Promise<Blob> {
  if (!Number.isInteger(page) || page < 1 || page > 255) throw new HttpError('invalid');
  return apiBlob('/api/v1/device/guide/{page}', { path: { page }, signal });
}

/** A pending preview is a normal reply. Never treat an error page as a map. */
export function navigationPreview(signal: AbortSignal): Promise<{ status: string; image?: Blob }> {
  const route = '/api/v1/navigation/map.png';
  return exchange('get', endpoint(route), { signal }, async (response, mime, active) => {
    const pending = response.status === 204;
    await checkResponse(response, mime, pending ? 204 : 200, active);
    const status = response.headers.get('x-nav-map-status');
    if (!status || (status === 'ready') === pending) throw new HttpError('invalid', response.status);
    if (pending) return { status };
    return { status, image: await readBlob(response, mime, active, downloads[route]) };
  });
}
