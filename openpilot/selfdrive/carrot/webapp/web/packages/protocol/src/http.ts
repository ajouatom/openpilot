import type { components, paths } from './schema.ts';

type Method = 'get' | 'post' | 'patch' | 'delete';
type Json<T> = { content: { 'application/json': T } };
type Success<T> = { responses: { 200: Json<T> } | { 202: Json<T> } };
type NoContent = { responses: { 204: { content?: never } } };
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

function endpoint(route: keyof paths, params?: Record<string, string | number>) {
  const path = route.replace(/\{(\w+)\}/g, (_, key: string) => {
    const value = params?.[key];
    if (value == null || value === '' || value === '.' || value === '..') throw new HttpError('invalid');
    return encodeURIComponent(value);
  });
  return new URL(path, location.origin);
}

// Keep image decoding and loading in the browser, separate from JSON requests.
export function guidePageUrl(page: number) {
  return endpoint('/api/v1/device/guide/{page}', { page }).href;
}

export function send(url: URL, method: Method, body?: unknown, signal = AbortSignal.timeout(defaultTimeoutMs)) {
  return fetch(url, {
    method: method.toUpperCase(), signal, mode: 'same-origin', credentials: 'omit',
    cache: 'no-store', redirect: 'error', referrerPolicy: 'no-referrer',
    ...(body !== undefined && { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
  });
}

async function decode(response: Response, expectedStatus: number) {
  const mime = response.headers.get('content-type')?.split(';')[0]?.trim().toLowerCase();
  const { status } = response;
  if (!response.ok) {
    // A proxy can replace or drop the body. The HTTP status still carries the conflict.
    if (mime === 'application/problem+json') {
      const error = await response.json().catch(() => undefined);
      const requestId = response.headers.get('x-request-id');
      if (error?.status === status && typeof error.code === 'string' && typeof error.type === 'string'
        && typeof error.title === 'string' && typeof error.request_id === 'string' && error.request_id
        && (requestId === null || requestId === error.request_id))
        throw new HttpError('http', status, error);
    }
    throw new HttpError('http', status);
  }
  if (status !== expectedStatus) throw new HttpError('invalid', status);
  if (status === 204) return;
  if (mime !== 'application/json') throw new HttpError('invalid', status);
  return response.json();
}

/** One request, including body consumption. A missing reply never authorizes replaying a change. */
export function apiJson<M extends Method, P extends ApiRoute<M>>(
  method: M, route: P, options: Options<paths[P][M]>,
): Promise<Result<paths[P][M]>>;
export async function apiJson(method: Method, route: keyof paths, options: {
  signal?: AbortSignal; timeoutMs?: number; body?: unknown; expectedStatus?: 200 | 202 | 204;
  path?: Record<string, string | number>; query?: Record<string, string | number | boolean>;
}) {
  const url = endpoint(route, options.path);
  for (const [key, value] of Object.entries(options.query ?? {})) url.searchParams.set(key, String(value));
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
  try {
    const response = await send(url, method, options.body, signal);
    const data = await decode(response, options.expectedStatus ?? 200);
    signal.throwIfAborted();
    return data;
  } catch (error) {
    signal.throwIfAborted();
    if (error instanceof HttpError) throw error;
    throw new HttpError(error instanceof SyntaxError ? 'invalid' : 'network');
  } finally {
    clearTimeout(timer);
    options.signal?.removeEventListener('abort', cancel);
  }
}
