import type { components, paths } from './schema.ts';

export interface SessionCredentials {
  readonly session: string;
  readonly csrf: string;
}

// Callers keep credentials in memory. Never resolve a request against document.baseURI.
export async function sessionFetch(
  path: string,
  credentials: SessionCredentials,
  method: 'GET' | 'DELETE' | 'POST' = 'GET',
): Promise<Response> {
  if (typeof path !== 'string' || !/^\/api\/v1\/[\w-]+(?:\/[\w-]+)*$/.test(path)
    || (method !== 'GET' && method !== 'DELETE' && method !== 'POST')) {
    throw new TypeError('Invalid session request');
  }
  return send(path, credentials, method);
}

export async function updatePreferences(credentials: SessionCredentials, patch: components['schemas']['WebPreferencesPatch']) {
  const path = '/api/v1/web-settings' satisfies keyof paths;
  return send(path, credentials, 'PATCH', JSON.stringify(patch));
}

function send(path: string, { session, csrf }: SessionCredentials, method: string, body?: string) {
  const valid = (value: string) => typeof value === 'string' && /^[!-~]+$/.test(value);
  if (!valid(session) || (method !== 'GET' && !valid(csrf))) {
    throw new TypeError('Invalid session credentials');
  }
  const headers = new Headers({ Authorization: `Bearer ${session}` });
  if (body !== undefined) headers.set('Content-Type', 'application/json');
  if (method !== 'GET') headers.set('X-Carrot-CSRF', csrf);
  return fetch(new URL(path, location.origin), {
    method, headers, body: body ?? null, mode: 'same-origin', credentials: 'omit',
    cache: 'no-store', redirect: 'error', referrerPolicy: 'no-referrer',
  });
}
